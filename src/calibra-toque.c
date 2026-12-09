/*
 * calibra-toque: calibrador de touchscreen para libinput (X11).
 * Mostra 4 alvos, lê os toques (eventos de ponteiro emulados), calcula a matriz
 * afim 3x3 por mínimos quadrados e aplica em "libinput Calibration Matrix".
 * Grava o trecho do xorg.conf em /tmp/calibracao-toque.conf e imprime no stdout.
 * Uso: calibra-toque [nome_do_dispositivo]   (padrão: silead_ts)
 */
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static Display *d; static Window w; static GC gc; static int W, H;

static void texto(int y, const char *s) {
    int n = strlen(s); XDrawString(d, w, gc, W / 2 - n * 3, y, s, n);
}
static void alvo(int x, int y, const char *msg) {
    XClearWindow(d, w);
    XDrawLine(d, w, gc, x - 25, y, x + 25, y); XDrawLine(d, w, gc, x, y - 25, x, y + 25);
    XDrawArc(d, w, gc, x - 10, y - 10, 20, 20, 0, 360 * 64);
    texto(H / 2 + 60, msg); texto(H / 2 + 80, "Toque no centro do alvo (+)");
    XFlush(d);
}
static void le_toque(int *x, int *y) {
    XEvent e;
    XRaiseWindow(d, w); XFlush(d);   /* por cima de tudo (apps, barra, botões) */
    for (;;) { XNextEvent(d, &e); if (e.type == ButtonPress) { *x = e.xbutton.x_root; *y = e.xbutton.y_root; break; } }
    for (;;) { XNextEvent(d, &e); if (e.type == ButtonRelease) break; }
    usleep(250000);
}
/* resolve A (3x3) * p = b  (eliminação de Gauss) */
static int resolve3(double A[3][3], double b[3], double p[3]) {
    for (int i = 0; i < 3; i++) {
        int m = i; for (int k = i + 1; k < 3; k++) if (abs((int)(A[k][i]*1e6)) > abs((int)(A[m][i]*1e6))) m = k;
        for (int k = 0; k < 3; k++) { double t = A[i][k]; A[i][k] = A[m][k]; A[m][k] = t; }
        double t = b[i]; b[i] = b[m]; b[m] = t;
        if (A[i][i] == 0) return -1;
        for (int k = i + 1; k < 3; k++) { double f = A[k][i] / A[i][i]; for (int j = i; j < 3; j++) A[k][j] -= f * A[i][j]; b[k] -= f * b[i]; }
    }
    for (int i = 2; i >= 0; i--) { double s = b[i]; for (int j = i + 1; j < 3; j++) s -= A[i][j] * p[j]; p[i] = s / A[i][i]; }
    return 0;
}

int main(int argc, char **argv) {
    const char *dev = argc > 1 ? argv[1] : "silead_ts";
    /* instância única e sem o alternador por baixo (ele segurava o toque: o calibrador não registrava, 28/11) */
    if (system("[ $(pidof calibra-toque | wc -w) -gt 1 ]") == 0) return 0;
    if (system("killall alternador 2>/dev/null")) { }
    char cmd[512];
    snprintf(cmd, sizeof cmd, "xinput set-prop '%s' 'libinput Calibration Matrix' 1 0 0 0 1 0 0 0 1", dev);
    if (system(cmd) != 0) fprintf(stderr, "aviso: não consegui zerar a matriz de '%s'\n", dev);

    if (!(d = XOpenDisplay(NULL))) { fprintf(stderr, "sem DISPLAY\n"); return 1; }
    int s = DefaultScreen(d); W = DisplayWidth(d, s); H = DisplayHeight(d, s);
    XSetWindowAttributes a; a.override_redirect = True; a.background_pixel = WhitePixel(d, s);
    w = XCreateWindow(d, RootWindow(d, s), 0, 0, W, H, 0, CopyFromParent, InputOutput, CopyFromParent,
                      CWOverrideRedirect | CWBackPixel, &a);
    XSelectInput(d, w, ButtonPressMask | ButtonReleaseMask | ExposureMask);
    { FILE *fc = fopen("/tmp/calibrando", "w"); if (fc) fclose(fc); }   /* esconde botões flutuantes */
    XMapRaised(d, w);
    XGrabPointer(d, w, False, ButtonPressMask | ButtonReleaseMask, GrabModeAsync, GrabModeAsync, None, None, CurrentTime);
    gc = XCreateGC(d, w, 0, NULL); XSetForeground(d, gc, BlackPixel(d, s)); XSetLineAttributes(d, gc, 3, 0, 0, 0);
    XFlush(d); usleep(300000);

    /* 9 alvos: cantos e meios das bordas a ~5% (mede as bordas, onde o painel erra mais) + centro */
    enum { N = 9 };
    double tx[N] = {0.05, 0.5, 0.95, 0.95, 0.95, 0.5, 0.05, 0.05, 0.5};
    double ty[N] = {0.06, 0.06, 0.06, 0.5, 0.94, 0.94, 0.94, 0.5, 0.5};
    double rx[N], ry[N];
    for (int i = 0; i < N; i++) {
        char nome[32]; snprintf(nome, sizeof nome, "%d/%d", i + 1, N);
        int x, y; alvo((int)(tx[i] * W), (int)(ty[i] * H), nome); le_toque(&x, &y);
        rx[i] = (double)x / W; ry[i] = (double)y / H;
        printf("alvo %d: esperado (%d,%d) tocado (%d,%d)\n", i + 1, (int)(tx[i]*W), (int)(ty[i]*H), x, y);
    }
    /* mínimos quadrados: [rx ry 1] * [a b c]^T = tx ; idem para ty */
    double M[3][3] = {{0}}, bx[3] = {0}, by[3] = {0}, px[3], py[3];
    for (int i = 0; i < N; i++) {
        double v[3] = {rx[i], ry[i], 1};
        for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) M[r][c] += v[r] * v[c]; bx[r] += v[r] * tx[i]; by[r] += v[r] * ty[i]; }
    }
    double M2[3][3]; memcpy(M2, M, sizeof M);
    if (resolve3(M, bx, px) || resolve3(M2, by, py)) { fprintf(stderr, "toques inconsistentes; repita\n"); unlink("/tmp/calibrando"); return 2; }
    char mat[256];
    snprintf(mat, sizeof mat, "%.6f %.6f %.6f %.6f %.6f %.6f 0 0 1", px[0], px[1], px[2], py[0], py[1], py[2]);
    snprintf(cmd, sizeof cmd, "xinput set-prop '%s' 'libinput Calibration Matrix' %s", dev, mat);
    int ok = system(cmd) == 0;
    /* erro residual por alvo (px): mostra se o painel é não linear nas bordas */
    double emax = 0;
    FILE *lg = fopen("/mnt/sd/logs/calibracao.txt", "a");
    if (lg) for (int i = 0; i < N; i++) fprintf(lg, "alvo %d esperado %.0f,%.0f tocado %.0f,%.0f\n", i + 1, tx[i] * W, ty[i] * H, rx[i] * W, ry[i] * H);
    for (int i = 0; i < N; i++) {
        double ex = (px[0] * rx[i] + px[1] * ry[i] + px[2] - tx[i]) * W, ey = (py[0] * rx[i] + py[1] * ry[i] + py[2] - ty[i]) * H;
        double e = sqrt(ex * ex + ey * ey); if (e > emax) emax = e;
        printf("residuo alvo %d: %.1f px (dx %.1f dy %.1f)\n", i + 1, e, ex, ey);
        if (lg) fprintf(lg, "residuo alvo %d: %.1f px (dx %.1f dy %.1f)\n", i + 1, e, ex, ey);
    }
    if (lg) fclose(lg);
    /* persistente: no SD se houver (o S05cartao aplica no próximo boot), senão /tmp */
    const char *dst = access("/mnt/sd/logs", F_OK) == 0 ? "/mnt/sd/calibracao-toque.conf" : "/tmp/calibracao-toque.conf";
    FILE *f = fopen(dst, "w");
    if (f) {
        fprintf(f, "Section \"InputClass\"\n\tIdentifier \"calibracao-toque\"\n\tMatchProduct \"%s\"\n"
                   "\tOption \"CalibrationMatrix\" \"%s\"\nEndSection\n", dev, mat);
        fclose(f);
    }
    printf("MATRIZ: %s\n%s (salva em %s)\n", mat, ok ? "aplicada" : "ERRO ao aplicar", dst);
    sync();
    XClearWindow(d, w);
    char msg[96]; snprintf(msg, sizeof msg, "Calibracao aplicada e salva! erro maximo %.0f px", emax);
    texto(H / 2 - 10, ok ? msg : "Erro ao aplicar calibracao");
    texto(H / 2 + 10, "Toque na tela para sair");
    XFlush(d);
    { int x, y; le_toque(&x, &y); }
    XUngrabPointer(d, CurrentTime); XCloseDisplay(d);
    unlink("/tmp/calibrando");
    return ok ? 0 : 3;
}
