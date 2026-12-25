/*
 * calibra-toque 2.1 (23/12/2026): calibrador do touchscreen para libinput (X11), SEGURO como a troca de resolução de um PC.
 * 9 alvos → matriz afim por mínimos quadrados → "libinput Calibration Matrix".
 *
 * 2.0 (pedido do Alan, 23/12: o calibrador abriu por acidente, não tinha como cancelar e gravou no SD uma matriz com
 * resíduos de até 207 px; o toque ficou inutilizável e o /tmp/calibrando órfão escondia os botões flutuantes):
 *  - tela inicial "Começar / Cancelar": nada muda até tocar em Começar (abrir por acidente não estraga nada);
 *  - botão Cancelar grande sempre visível; 20 s sem toque = cancela; Home (o "teclas" manda SIGTERM), Esc e
 *    XF86HomePage/Back também cancelam. Cancelar = volta a matriz anterior e não grava nada;
 *  - resultado ruim (resíduo médio > 15 px, algum alvo > 30 px ou matriz absurda) não é aplicado:
 *    "Toques imprecisos — Refazer / Cancelar";
 *  - resultado bom é aplicado e pede confirmação: "O toque está certo? Salvar / Refazer / Cancelar" com 15 s;
 *    sem resposta volta à anterior. Só o Salvar grava no SD (e guarda a anterior em <conf>.anterior);
 *  - qualquer saída (SIGTERM/SIGINT/SIGHUP, erro, falha) remove /tmp/calibrando e restaura a matriz se não salvou
 *    (atexit + tratadores; nos sinais de erro, restauração assíncrona com xinput).
 * 2.1 (23/12): "cobrir a tela inteira": os 4 cantos brutos do sensor têm de chegar à borda (restrição nos mínimos
 *    quadrados; ver ajusta_eixo) e alvos mais perto das bordas (4%/96%).
 * Limites (histórico /mnt/sd/logs/calibracao.txt, 23/12): calibrações boas têm resíduo médio 4–9 px e máximo ≤ 18 px;
 * as ruins, máximo de 34 a 570 px.
 *
 * Orientação (19/12): libinput aplica a Calibration Matrix no espaço do SENSOR e o X aplica DEPOIS a "Coordinate
 * Transformation Matrix" (rotação do gira-tela). Alvos na tela girada; toque e alvo voltam ao espaço do painel antes do
 * ajuste; a matriz salva vale em todas as orientações.
 *
 * Uso: calibra-toque [dispositivo]   (padrão silead_ts)
 * Variáveis (teste automático, calibra-teste):
 *   CALIBRA_CONF=arq      onde salvar (padrão /mnt/sd/calibracao-toque.conf; sem SD, /tmp/calibracao-toque.conf)
 *   CALIBRA_LOG=arq       registro dos toques (padrão /mnt/sd/logs/calibracao.txt)
 *   CALIBRA_ESTADO=arq    estado e zonas para o teste (fase, alvo, alvo_x/y, media, maximo, restam, fim)
 *   CALIBRA_MATRIZ_ARQ=f  matriz num arquivo em vez do X (Xvfb, sem libinput)
 *   CALIBRA_ESPERA=s      inatividade (padrão 20)   CALIBRA_CONFIRMA=s  confirmação (padrão 15)
 *   CALIBRA_ROT=normal|direita|esquerda|invertida   força a orientação
 * Saída: 0 salvo; 1 cancelado (botão, inatividade, tecla, sinal, sem confirmação); 2 erro (nada mudou).
 */
#define _GNU_SOURCE
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <X11/XF86keysym.h>
#include <X11/extensions/XInput2.h>
#include <cairo/cairo-xlib.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "estacao.h"
#include "idioma.h"
#include "texto-util.h"

#define MARCA "/tmp/calibrando"
#define LIM_MEDIA 15.0
#define LIM_MAX 30.0
#define LIM_MEIO 12.0   /* 2.1: "cobrir a tela" só se o alvo do centro continuar a ≤ 12 px */
enum { Z_COMECAR = 1, Z_CANCELAR = 2, Z_REFAZER = 3, Z_SALVAR = 4 };
enum { T_TOQUE = 1, T_TEMPO = 0, T_SINAL = -1, T_TECLA = -2 };
enum { N = 9 };

static Display *d; static Window w; static int W, H;
static cairo_surface_t *sup; static cairo_t *cr;
static const char *dev = "silead_ts";
static char conf[300], logp[300];
static const char *arq_matriz;
static int espera_s = 20, confirma_s = 15;
static int xi_dev = -1; static Atom a_cal = None, a_float = None;
static double M_ant[9];
static const double M_ID[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
static volatile sig_atomic_t ativa_ant = 1;   /* a matriz ativa é a anterior (nada a restaurar) */
static volatile sig_atomic_t sinal;
static int tubo[2] = {-1, -1};
static const char *motivo = "erro";
/* restauração de emergência (sinais de erro): tudo pronto antes, só chamadas seguras no tratador */
static char em_num[9][24], em_linha[260]; static char *em_argv[16];

static enum { INICIO, ALVOS, RUIM, CONFIRMA, SALVO } fase;
static int alvo_i, apertada = -1, restam;
/* 2.1 (23/12): alvos mais perto das bordas (4%/96%; antes 5–6%/94–95%), para o ajuste enxergar a faixa de baixo */
static double tx[N] = {0.04, 0.5, 0.96, 0.96, 0.96, 0.5, 0.04, 0.04, 0.5};
static double ty[N] = {0.04, 0.04, 0.04, 0.5, 0.96, 0.96, 0.96, 0.5, 0.5};
static double media, maximo; static int pior;
static double media_mq, maximo_mq, canto_falta, meio;   /* resíduo dos mínimos quadrados puros; pior canto bruto antes da borda (px) */
static int cobre = -1;                           /* "cobrir a tela": 1 aplicada, 0 recusada (resíduo), -1 não precisou */
static int marcas_x[8], marcas_y[8], nmarcas;

static double agora(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }

/* ---------------- orientação ---------------- */
static int rot;   /* 0 normal, 1 direita, 2 esquerda, 3 invertida */
static void le_rotacao(void) {
    const char *e = getenv("CALIBRA_ROT"); char v[32];
    snprintf(v, sizeof v, "%s", e ? e : conf_le("tela_rotacao", "normal"));
    rot = !strcmp(v, "direita") ? 1 : !strcmp(v, "esquerda") ? 2 : !strcmp(v, "invertida") ? 3 : 0;
}
/* mesmas matrizes do gira-tela, em coordenadas normalizadas: painel (u,v) → tela (x,y), e a inversa */
static void gira(double u, double v, double *x, double *y) {
    switch (rot) { case 1: *x = v; *y = 1 - u; break; case 2: *x = 1 - v; *y = u; break;
                   case 3: *x = 1 - u; *y = 1 - v; break; default: *x = u; *y = v; }
}
static void desgira(double x, double y, double *u, double *v) {
    switch (rot) { case 1: *u = 1 - y; *v = x; break; case 2: *u = y; *v = 1 - x; break;
                   case 3: *u = 1 - x; *v = 1 - y; break; default: *u = x; *v = y; }
}

/* ---------------- matriz (X ou arquivo) ---------------- */
static int acha_dev(void) {
    int n, id = -1; XIDeviceInfo *di = XIQueryDevice(d, XIAllDevices, &n);
    for (int i = 0; di && i < n; i++)
        if (!strcmp(di[i].name, dev) && di[i].use != XIMasterPointer && di[i].use != XIMasterKeyboard) { id = di[i].deviceid; break; }
    if (di) XIFreeDeviceInfo(di);
    return id;
}
static int le_matriz(double *m) {
    if (arq_matriz) {
        memcpy(m, M_ID, sizeof M_ID); FILE *f = fopen(arq_matriz, "r"); if (!f) return 1;
        double t[9]; int k = 0; while (k < 9 && fscanf(f, "%lf", &t[k]) == 1) k++;
        fclose(f); if (k == 9) memcpy(m, t, sizeof t);
        return 1;
    }
    if (xi_dev < 0 || a_cal == None) return 0;
    Atom tipo; int fmt; unsigned long n, resto; unsigned char *v = NULL;
    if (XIGetProperty(d, xi_dev, a_cal, 0, 9, False, AnyPropertyType, &tipo, &fmt, &n, &resto, &v) != Success || !v) return 0;
    int ok = fmt == 32 && n == 9;
    if (ok) { a_float = tipo; for (int i = 0; i < 9; i++) m[i] = ((float *)v)[i]; }
    XFree(v); return ok;
}
static void mat_txt(const double *m, char *o, size_t n) {
    snprintf(o, n, "%.6f %.6f %.6f %.6f %.6f %.6f 0 0 1", m[0], m[1], m[2], m[3], m[4], m[5]);
}
static int poe_matriz(const double *m) {
    if (arq_matriz) { char t[260]; mat_txt(m, t, sizeof t); strcat(t, "\n"); return tu_grava(arq_matriz, t, strlen(t)) == 0; }
    float f[9]; for (int i = 0; i < 9; i++) f[i] = (float)m[i];
    XIChangeProperty(d, xi_dev, a_cal, a_float, 32, PropModeReplace, (unsigned char *)f, 9); XSync(d, False);
    double c[9]; if (!le_matriz(c)) return 0;
    for (int i = 0; i < 6; i++) if (fabs(c[i] - m[i]) > 1e-4) return 0;
    return 1;
}
static void prepara_emergencia(void) {
    mat_txt(M_ant, em_linha, sizeof em_linha - 1); strcat(em_linha, "\n");
    int k = 0; em_argv[k++] = "xinput"; em_argv[k++] = "set-prop"; em_argv[k++] = (char *)dev;
    em_argv[k++] = "libinput Calibration Matrix";
    for (int i = 0; i < 9; i++) { snprintf(em_num[i], sizeof em_num[i], "%.6f", M_ant[i]); em_argv[k++] = em_num[i]; }
    em_argv[k] = NULL;
}
/* só chamadas seguras em tratador de sinal */
static void restaura_emergencia(void) {
    unlink(MARCA);
    if (ativa_ant) return;
    if (arq_matriz) {
        int fd = open(arq_matriz, O_WRONLY | O_TRUNC | O_CREAT, 0644);
        if (fd >= 0) { if (write(fd, em_linha, strlen(em_linha)) < 0) {} close(fd); }
    } else {
        pid_t p = fork();
        if (p == 0) { execvp("xinput", em_argv); _exit(127); }
        if (p > 0) waitpid(p, NULL, 0);
    }
    ativa_ant = 1;
}

/* ---------------- estado para o teste ---------------- */
static const char *NOME_FASE[] = {"inicio", "alvos", "ruim", "confirma", "salvo"};
static void publica(int final) {
    if (!tu_estado_abre("CALIBRA_ESTADO")) return;
    int ax = (int)(tx[alvo_i] * W), ay = (int)(ty[alvo_i] * H);
    fprintf(tu_est_f, "fase=%s\nalvo=%d\nalvo_x=%d\nalvo_y=%d\nW=%d\nH=%d\norigem=0 0\nrestam=%d\nmedia=%.1f\nmaximo=%.1f\npior=%d\nrot=%d\npid=%d\nespera=%d\nconfirma=%d\n"
            "media_mq=%.1f\nmaximo_mq=%.1f\ncobre=%d\ncanto_falta=%.1f\nmeio=%.1f\n",
            final ? "fim" : NOME_FASE[fase], alvo_i + 1, ax, ay, W, H, restam, media, maximo, pior + 1, rot, (int)getpid(), espera_s, confirma_s,
            media_mq, maximo_mq, cobre, canto_falta, meio);
    if (final) { fprintf(tu_est_f, "fim=%s\n", motivo); zonas_limpa(); }
    tu_estado_fecha();
}

/* ---------------- desenho ---------------- */
static double bw, bh = 64;
static void botao(double x, double y, double lw, const char *rot_, const char *cor, int id) {
    if (apertada == id) { est_cor(cr, "#000000", 0.25); est_ret(cr, x - 4, y - 4, lw + 8, bh + 8, 14); cairo_fill(cr); }
    if (EST_98) est_botao(cr, x, y, lw, bh, rot_, cor, 20);
    else { est_botao(cr, x, y, lw, bh, "", cor, 20); est_cor(cr, "#ffffff", 1); est_rotulo(cr, rot_, x + lw / 2, y + bh / 2 + 20 * 0.36, lw - 10, 20, 1, 1); }   /* F6: abrevia */
    zona(x, y, lw, bh, id);
}
/* n botões lado a lado, centralizados em y */
static double ext, ult;   /* F6: altura extra dos parágrafos quebrados (empurra o resto) e o fim do último texto */
static void botoes(double y, int n, const int *ids, const char **rots, const char **cores) {
    if (y < ult + 24) y = ult + 24;   /* F6: os botões descem se o texto cresceu */
    if (y + bh > H - 8) y = H - 8 - bh;
    double gap = 16; bw = (W - 40 - gap * (n - 1)) / n; if (bw > 220) bw = 220;
    double x0 = (W - (n * bw + (n - 1) * gap)) / 2;
    for (int i = 0; i < n; i++) botao(x0 + i * (bw + gap), y, bw, rots[i], cores[i], ids[i]);
}
/* uma linha centrada; se não couber, quebra (até 4 linhas) e empurra as de baixo */
static void linha(const char *s, double y, double tam, int negrito, const char *cor) {
    est_cor(cr, cor, 1); y += ext;
    if (est_mede(cr, s, tam, negrito) <= W - 40) est_rotulo(cr, s, W / 2.0, y, W - 40, tam, negrito, 1);
    else { double h = est_texto_caixa(cr, s, 20, y - tam * EST_FONTE * 0.95, W - 40, tam, negrito, 4, 1); ext += h - est_entrelinha(tam); y += h - est_entrelinha(tam); }
    if (y + tam * EST_FONTE * 0.3 > ult) ult = y + tam * EST_FONTE * 0.3;
}
static void desenha(void) {
    cairo_push_group(cr); est_fundo(cr, W, H); zonas_limpa();
    char b[200]; double k = EST_FONTE > 1 ? EST_FONTE : 1; ext = 0; ult = 0;
    switch (fase) {
    case INICIO: {
        double y = H * 0.22;
        linha(_("Calibrar o toque"), y, 26, 1, T.texto);
        linha(_("Você vai tocar no centro de 9 alvos."), y + 44 * k, 16, 0, T.texto);
        linha(_("A calibração atual continua valendo até você tocar em Salvar."), y + 72 * k, 14, 0, T.texto2);
        snprintf(b, sizeof b, _("Sem nenhum toque por %d s, fecha sozinho sem mudar nada."), espera_s);
        linha(b, y + 98 * k, 14, 0, T.texto2);
        int ids[] = {Z_COMECAR, Z_CANCELAR}; const char *r[] = {_("Começar"), _("Cancelar")}, *c[] = {T.destaque, T.perigo};
        botoes(H * 0.62, 2, ids, r, c);
        break; }
    case ALVOS: {
        int x = (int)(tx[alvo_i] * W), y = (int)(ty[alvo_i] * H);
        est_cor(cr, T.perigo, 1); cairo_set_line_width(cr, 3);
        cairo_move_to(cr, x - 25, y); cairo_line_to(cr, x + 25, y); cairo_move_to(cr, x, y - 25); cairo_line_to(cr, x, y + 25); cairo_stroke(cr);
        cairo_arc(cr, x, y, 10, 0, 2 * M_PI); cairo_stroke(cr);
        snprintf(b, sizeof b, _("Toque no centro do alvo (%d de %d)"), alvo_i + 1, N);
        linha(b, H * 0.30, 18, 1, T.texto);
        snprintf(b, sizeof b, _("Sem toque por %d s, cancela sozinho."), espera_s);
        linha(b, H * 0.30 + 28 * k, 13, 0, T.texto2);
        bw = 220; botao((W - bw) / 2, H * 0.70 > ult + 24 ? H * 0.70 : ult + 24, bw, _("Cancelar"), T.perigo, Z_CANCELAR);
        break; }
    case RUIM: {
        double y = H * 0.22;
        linha(_("Toques imprecisos"), y, 26, 1, T.perigo);
        snprintf(b, sizeof b, _("Erro médio %s px, maior %s px (alvo %d)."), idioma_dec(media, 0), idioma_dec(maximo, 0), pior + 1);
        linha(b, y + 44 * k, 16, 0, T.texto);
        linha(_("A calibração anterior continua valendo. Nada foi gravado."), y + 72 * k, 14, 0, T.texto2);
        int ids[] = {Z_REFAZER, Z_CANCELAR}; const char *r[] = {_("Refazer"), _("Cancelar")}, *c[] = {T.destaque, T.perigo};
        botoes(H * 0.62, 2, ids, r, c);
        break; }
    case CONFIRMA: {
        double y = H * 0.20;
        linha(_("O toque está certo?"), y, 26, 1, T.texto);
        linha(_("Toque em alguns pontos: a marca deve aparecer sob o dedo."), y + 44 * k, 15, 0, T.texto);
        snprintf(b, sizeof b, _("Sem resposta, volta à calibração anterior em %d s."), restam);
        linha(b, y + 72 * k, 15, 1, T.perigo);
        for (int i = 0; i < nmarcas; i++) {
            est_cor(cr, T.destaque, 1); cairo_set_line_width(cr, 2);
            cairo_move_to(cr, marcas_x[i] - 12, marcas_y[i]); cairo_line_to(cr, marcas_x[i] + 12, marcas_y[i]);
            cairo_move_to(cr, marcas_x[i], marcas_y[i] - 12); cairo_line_to(cr, marcas_x[i], marcas_y[i] + 12); cairo_stroke(cr);
        }
        int ids[] = {Z_SALVAR, Z_REFAZER, Z_CANCELAR}; const char *r[] = {_("Salvar"), _("Refazer"), _("Cancelar")};
        const char *c[] = {T.ok, T.destaque, T.perigo};
        botoes(H * 0.60, 3, ids, r, c);
        break; }
    case SALVO:
        linha(_("Calibração salva"), H * 0.42, 26, 1, T.ok);
        snprintf(b, sizeof b, _("Erro médio %s px."), idioma_dec(media, 1));
        linha(b, H * 0.42 + 40 * k, 16, 0, T.texto);
        break;
    }
    cairo_pop_group_to_source(cr); cairo_paint(cr); cairo_surface_flush(sup); if (d) XFlush(d);
    publica(0);
}

/* ---------------- eventos ---------------- */
static void ao_sinal(int s) { sinal = s; if (tubo[1] >= 0 && write(tubo[1], "x", 1) < 0) {} }
static void ao_erro(int s) { restaura_emergencia(); signal(s, SIG_DFL); raise(s); }
static int erro_x(Display *dp, XErrorEvent *e) { (void)dp; (void)e; return 0; }
static int x_caiu(Display *dp) { (void)dp; unlink(MARCA); _exit(2); return 0; }   /* X morreu: a matriz morre com ele */

/* próximo evento até "ate"; 1 evento, 0 prazo, -1 sinal */
static int proximo(XEvent *e, double ate) {
    int xfd = ConnectionNumber(d);
    for (;;) {
        if (sinal) return -1;
        if (XPending(d)) { XNextEvent(d, e); return 1; }
        double r = ate - agora(); if (r <= 0) return 0;
        fd_set fs; FD_ZERO(&fs); FD_SET(xfd, &fs); FD_SET(tubo[0], &fs);
        struct timeval tv = {(long)r, (long)((r - (long)r) * 1e6)};
        int k = select((xfd > tubo[0] ? xfd : tubo[0]) + 1, &fs, NULL, NULL, &tv);
        if (k > 0 && FD_ISSET(tubo[0], &fs)) { char b[16]; if (read(tubo[0], b, sizeof b) < 0) {} }
    }
}
static int tecla_cancela(XEvent *e) {
    KeySym ks = XLookupKeysym(&e->xkey, 0);
    return ks == XK_Escape || ks == XF86XK_HomePage || ks == XF86XK_Back || ks == XK_Home;
}
/* um toque completo (apertar + soltar): posição do apertar, zona do apertar e do soltar */
static int toque(double ate, int *x, int *y, int *zp, int *zs) {
    XEvent e;
    for (;;) {
        int r = proximo(&e, ate);
        if (r <= 0) return r == 0 ? T_TEMPO : T_SINAL;
        if (e.type == Expose) { if (e.xexpose.count == 0) desenha(); continue; }
        if (e.type == KeyPress && tecla_cancela(&e)) return T_TECLA;
        if (e.type != ButtonPress || e.xbutton.button != 1) continue;
        *x = e.xbutton.x_root; *y = e.xbutton.y_root; *zp = zona_em(*x, *y); *zs = -1;
        if (*zp > 0) { apertada = *zp; desenha(); }
        double lim = agora() + 10;
        for (;;) {
            r = proximo(&e, lim);
            if (r < 0) { apertada = -1; return T_SINAL; }
            if (r == 0) break;
            if (e.type == KeyPress && tecla_cancela(&e)) { apertada = -1; return T_TECLA; }
            if (e.type == ButtonRelease && e.xbutton.button == 1) { *zs = zona_em(e.xbutton.x_root, e.xbutton.y_root); break; }
        }
        if (apertada > 0) { apertada = -1; desenha(); }
        return T_TOQUE;
    }
}
static int sai_por(int r) {   /* T_TEMPO/T_SINAL/T_TECLA → motivo; devolve 1 se é para sair */
    if (r == T_TEMPO) motivo = "inatividade";
    else if (r == T_SINAL) motivo = "sinal";
    else if (r == T_TECLA) motivo = "tecla";
    else return 0;
    return 1;
}

/* ---------------- cálculo ---------------- */
static int matriz_sana(const double *m) {   /* o painel do Ainol erra poucos %: matriz longe da identidade = toques errados */
    return fabs(m[0] - 1) < 0.25 && fabs(m[4] - 1) < 0.25 && fabs(m[1]) < 0.25 && fabs(m[3]) < 0.25 && fabs(m[2]) < 0.2 && fabs(m[5]) < 0.2;
}
/* resolve A (n×n, n ≤ 6) * x = b (Gauss com pivô); -1 se singular */
static int resolve_n(int n, double A[6][6], double b[6], double x[6]) {
    for (int i = 0; i < n; i++) {
        int m = i; for (int k = i + 1; k < n; k++) if (fabs(A[k][i]) > fabs(A[m][i])) m = k;
        for (int k = 0; k < n; k++) { double t = A[i][k]; A[i][k] = A[m][k]; A[m][k] = t; }
        double t = b[i]; b[i] = b[m]; b[m] = t;
        if (fabs(A[i][i]) < 1e-12) return -1;
        for (int k = i + 1; k < n; k++) { double f = A[k][i] / A[i][i]; for (int j = i; j < n; j++) A[k][j] -= f * A[i][j]; b[k] -= f * b[i]; }
    }
    for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int j = i + 1; j < n; j++) s -= A[i][j] * x[j]; x[i] = s / A[i][i]; }
    return 0;
}
/* alcance bruto do sensor (normalizado pelo absinfo): padrão o quadrado inteiro; CALIBRA_ALCANCE="u0 u1 v0 v1" troca */
static double alc[4] = {0, 1, 0, 1};
/* "Cobrir a tela inteira" (2.1, 23/12; docs/03 ~12:40): os mínimos quadrados só com alvos internos comprimiam a borda
   (bruto Y 479 caía em 447–458 px: a faixa de baixo ficava inalcançável). Agora cada eixo da matriz (p = a·u + b·v + c,
   no espaço do painel) é ajustado com os 4 cantos brutos obrigados a chegar à borda: no lado 0, p(canto) ≤ e; no lado 1,
   p(canto) ≥ 1 − e (e = 2 px). É um QP minúsculo (3 incógnitas, 4 restrições): testa todos os conjuntos de restrições
   ativas (até 3, como igualdade, sistema KKT) e fica com a solução viável de menor custo (convexo: é o ótimo).
   eixo 0 = u (x do painel), 1 = v. cobrir = 0 → mínimos quadrados puros. 0 = ok. */
static int ajusta_eixo(const double *su, const double *sv, const double *alvo, int eixo, double e, int cobrir, double p[3]) {
    double G[3][3] = {{0}}, g[3] = {0};
    for (int i = 0; i < N; i++) {
        double v[3] = {su[i], sv[i], 1};
        for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) G[r][c] += v[r] * v[c]; g[r] += v[r] * alvo[i]; }
    }
    double C[4][3], dd[4]; int nc = 0;
    for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) {
        double u = alc[a], v = alc[2 + b]; int lado = eixo == 0 ? a : b;
        if (!lado) { C[nc][0] = u; C[nc][1] = v; C[nc][2] = 1; dd[nc] = e; }             /* p ≤ e */
        else { C[nc][0] = -u; C[nc][1] = -v; C[nc][2] = -1; dd[nc] = -(1 - e); }         /* −p ≤ −(1 − e) */
        nc++;
    }
    double melhor = -1;
    for (int mask = 0; mask < 16; mask++) {
        int S[4], n = 0; for (int k = 0; k < 4; k++) if (mask & (1 << k)) S[n++] = k;
        if (n > 3 || (!cobrir && n)) continue;
        double K[6][6] = {{0}}, rhs[6] = {0}, x[6];
        for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) K[r][c] = G[r][c]; rhs[r] = g[r]; }
        for (int k = 0; k < n; k++) { for (int c = 0; c < 3; c++) { K[c][3 + k] = C[S[k]][c]; K[3 + k][c] = C[S[k]][c]; } rhs[3 + k] = dd[S[k]]; }
        if (resolve_n(3 + n, K, rhs, x)) continue;
        int viavel = 1;
        if (cobrir) for (int k = 0; k < 4; k++) if (C[k][0] * x[0] + C[k][1] * x[1] + C[k][2] * x[2] > dd[k] + 1e-9) viavel = 0;
        if (!viavel) continue;
        double custo = 0;
        for (int i = 0; i < N; i++) { double r = x[0] * su[i] + x[1] * sv[i] + x[2] - alvo[i]; custo += r * r; }
        if (melhor < 0 || custo < melhor) { melhor = custo; p[0] = x[0]; p[1] = x[1]; p[2] = x[2]; }
    }
    return melhor < 0 ? -1 : 0;
}
/* resíduos (px na tela) de uma matriz; devolve a média, *mx o maior e *pi o pior alvo; lg != NULL registra cada alvo */
static double residuos(const double *su, const double *sv, const double *rx, const double *ry, const double *px, const double *py, double *mx, int *pi, FILE *lg) {
    double soma = 0; *mx = 0; *pi = 0;
    for (int i = 0; i < N; i++) {
        double gx, gy;   /* onde o toque cai agora: calibração (painel) e depois a rotação, comparado ao alvo na tela */
        gira(px[0] * su[i] + px[1] * sv[i] + px[2], py[0] * su[i] + py[1] * sv[i] + py[2], &gx, &gy);
        double ex = (gx - tx[i]) * W, ey = (gy - ty[i]) * H, e = sqrt(ex * ex + ey * ey);
        soma += e; if (e > *mx) { *mx = e; *pi = i; }
        if (lg) fprintf(lg, "alvo %d esperado %.0f,%.0f tocado %.0f,%.0f residuo %.1f px (dx %.1f dy %.1f)\n",
                        i + 1, tx[i] * W, ty[i] * H, rx[i] * W, ry[i] * H, e, ex, ey);
    }
    return soma / N;
}
/* erro (px na tela) de um ponto i com a matriz (px, py) */
static double ponto_erro(double u, double v, int i, const double *px, const double *py) {
    double gx, gy; gira(px[0] * u + px[1] * v + px[2], py[0] * u + py[1] * v + py[2], &gx, &gy);
    return hypot((gx - tx[i]) * W, (gy - ty[i]) * H);
}
/* quanto o pior canto bruto fica ANTES da borda (px no painel; ≤ 0 = alcança) */
static double falta_canto(const double *px, const double *py, double Wp, double Hp) {
    double f = -1e9;
    for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) {
        double u = alc[a], v = alc[2 + b], x = px[0] * u + px[1] * v + px[2], y = py[0] * u + py[1] * v + py[2];
        double fx = a ? (1 - x) * Wp : x * Wp, fy = b ? (1 - y) * Hp : y * Hp;
        if (fx > f) f = fx;
        if (fy > f) f = fy;
    }
    return f;
}
/* ajusta a matriz aos toques (rx,ry na tela, normalizados); devolve 1 se aceitável */
static int calcula(const double *rx, const double *ry, double *M) {
    double su[N], sv[N], au[N], av[N];
    for (int i = 0; i < N; i++) { desgira(rx[i], ry[i], &su[i], &sv[i]); desgira(tx[i], ty[i], &au[i], &av[i]); }
    const char *ea = getenv("CALIBRA_ALCANCE");
    if (ea && sscanf(ea, "%lf %lf %lf %lf", &alc[0], &alc[1], &alc[2], &alc[3]) != 4) { alc[0] = 0; alc[1] = 1; alc[2] = 0; alc[3] = 1; }
    double Wp = rot == 1 || rot == 2 ? H : W, Hp = rot == 1 || rot == 2 ? W : H;   /* dimensões do painel (sem girar) */
    double px0[3], py0[3], px[3], py[3];
    media = maximo = media_mq = maximo_mq = 999; pior = 0; cobre = -1; canto_falta = 0; meio = 0;
    if (ajusta_eixo(su, sv, au, 0, 0, 0, px0) || ajusta_eixo(su, sv, av, 1, 0, 0, py0)) return 0;
    FILE *lg = fopen(logp, "a");
    if (lg) { time_t t = time(NULL); char h[32]; strftime(h, sizeof h, "%d/%m/%Y %H:%M:%S", localtime(&t)); fprintf(lg, "== %s calibra-toque 2.1 (%dx%d rot %d)\n", h, W, H, rot); }
    int pmq; media_mq = residuos(su, sv, rx, ry, px0, py0, &maximo_mq, &pmq, lg);
    int ok_mq = media_mq <= LIM_MEDIA && maximo_mq <= LIM_MAX;
    double f0 = falta_canto(px0, py0, Wp, Hp);
    memcpy(px, px0, sizeof px); memcpy(py, py0, sizeof py);
    if (f0 > 2.5 && ok_mq) {   /* algum canto não chega à borda: refaz com a restrição */
        double cx[3], cy[3], m2; int p2;
        if (!ajusta_eixo(su, sv, au, 0, 2.0 / Wp, 1, cx) && !ajusta_eixo(su, sv, av, 1, 2.0 / Hp, 1, cy)) {
            if (lg) fprintf(lg, "cobrir a tela: cantos %.1f px antes da borda; resíduos com a restrição:\n", f0);
            double me2 = residuos(su, sv, rx, ry, cx, cy, &m2, &p2, lg), m9 = ponto_erro(su[N - 1], sv[N - 1], N - 1, cx, cy);
            /* "sem piorar demais o meio": aceita dentro dos limites de qualquer calibração e com o alvo do centro a ≤ LIM_MEIO (12 px).
               O erro que sobra fica na faixa onde o sensor comprime (perto da borda), que é a troca escolhida (docs/03) */
            if (me2 <= LIM_MEDIA && m2 <= LIM_MAX && m9 <= LIM_MEIO) { memcpy(px, cx, sizeof px); memcpy(py, cy, sizeof py); cobre = 1; }
            else cobre = 0;
            if (lg) fprintf(lg, "cobrir a tela: média %.1f máximo %.1f centro %.1f px → %s\n",
                            me2, m2, m9, cobre ? "aplicada" : "recusada (piora demais)");
        } else cobre = 0;
    }
    double m[9] = {px[0], px[1], px[2], py[0], py[1], py[2], 0, 0, 1}; memcpy(M, m, sizeof m);
    media = residuos(su, sv, rx, ry, px, py, &maximo, &pior, NULL);
    canto_falta = falta_canto(px, py, Wp, Hp); meio = ponto_erro(su[N - 1], sv[N - 1], N - 1, px, py);
    int ok = media <= LIM_MEDIA && maximo <= LIM_MAX && matriz_sana(M);
    char mt[200]; mat_txt(M, mt, sizeof mt);
    if (lg) { fprintf(lg, "MATRIZ: %s media %.1f maximo %.1f (mínimos quadrados %.1f/%.1f) canto %.1f px → %s\n", mt, media, maximo, media_mq, maximo_mq,
                      canto_falta, ok ? "aplicada para confirmar" : "RECUSADA"); fclose(lg); }
    printf("MATRIZ: %s media %.1f px maximo %.1f px (alvo %d; mq %.1f/%.1f; cobre %d; canto %.1f px) %s\n", mt, media, maximo, pior + 1,
           media_mq, maximo_mq, cobre, canto_falta, ok ? "ok" : "recusada");
    return ok;
}
static void registra(const char *s) { FILE *lg = fopen(logp, "a"); if (lg) { fprintf(lg, "%s\n", s); fclose(lg); } }
static int grava_conf(const double *M) {
    int n = 0; char *velho = tu_le(conf, &n), ant[320];
    snprintf(ant, sizeof ant, "%s.anterior", conf);
    if (velho) { tu_grava(ant, velho, n); free(velho); }
    char mt[200], t[600]; mat_txt(M, mt, sizeof mt);
    int k = snprintf(t, sizeof t, "Section \"InputClass\"\n\tIdentifier \"calibracao-toque\"\n\tMatchProduct \"%s\"\n"
                                  "\tOption \"CalibrationMatrix\" \"%s\"\nEndSection\n", dev, mt);
    int ok = tu_grava(conf, t, k) == 0; sync();
    return ok;
}

/* ---------------- fluxo ---------------- */
/* 0 salvo; 1 cancelado (motivo diz por quê) */
static int fluxo(void) {
    int x, y, zp, zs, r;
    fase = INICIO;
    for (double lim = agora() + espera_s;;) {
        desenha(); r = toque(lim, &x, &y, &zp, &zs);
        if (sai_por(r)) return 1;
        if (zp > 0 && zs == zp && zp == Z_CANCELAR) { motivo = "cancelado"; return 1; }
        if (zp > 0 && zs == zp && zp == Z_COMECAR) break;
        lim = agora() + espera_s;
    }
refaz:;
    double rx[N], ry[N], Mn[9];
    ativa_ant = 0;   /* antes de mexer: se cair agora, a restauração age */
    if (!poe_matriz(M_ID)) { motivo = "erro ao aplicar"; return 1; }
    fase = ALVOS;
    for (alvo_i = 0; alvo_i < N; alvo_i++) {
        for (double lim = agora() + espera_s;;) {
            desenha(); r = toque(lim, &x, &y, &zp, &zs);
            if (sai_por(r)) return 1;
            if (zp == Z_CANCELAR) { if (zs == zp) { motivo = "cancelado"; return 1; } lim = agora() + espera_s; continue; }
            rx[alvo_i] = (double)x / W; ry[alvo_i] = (double)y / H;
            usleep(150000); break;
        }
    }
    alvo_i = 0;
    int bom = calcula(rx, ry, Mn);
    if (!bom) {
        if (!poe_matriz(M_ant)) { motivo = "erro ao restaurar"; return 1; }
        ativa_ant = 1; fase = RUIM;
        for (double lim = agora() + espera_s;;) {
            desenha(); r = toque(lim, &x, &y, &zp, &zs);
            if (sai_por(r)) return 1;
            if (zp > 0 && zs == zp && zp == Z_CANCELAR) { motivo = "cancelado"; return 1; }
            if (zp > 0 && zs == zp && zp == Z_REFAZER) goto refaz;
            lim = agora() + espera_s;
        }
    }
    if (!poe_matriz(Mn)) { motivo = "erro ao aplicar"; return 1; }
    fase = CONFIRMA; nmarcas = 0;
    double prazo = agora() + confirma_s;
    for (;;) {
        double falta = prazo - agora();
        if (falta <= 0) { motivo = "sem confirmacao"; registra("sem confirmação: voltou à anterior"); return 1; }
        restam = (int)ceil(falta);
        desenha();
        double tick = prazo - (restam - 1); if (tick > prazo) tick = prazo;   /* acorda quando o número muda */
        r = toque(tick, &x, &y, &zp, &zs);
        if (r == T_TEMPO) continue;
        if (sai_por(r)) return 1;
        if (zp > 0 && zs == zp) {
            if (zp == Z_CANCELAR) { motivo = "cancelado"; registra("cancelada na confirmação"); return 1; }
            if (zp == Z_REFAZER) goto refaz;
            if (zp == Z_SALVAR) {
                if (!grava_conf(Mn)) { motivo = "erro ao gravar"; return 1; }
                ativa_ant = 1;   /* a nova agora é a oficial: não restaurar */
                char s[400], mt[200]; mat_txt(Mn, mt, sizeof mt); snprintf(s, sizeof s, "SALVA em %s: %s", conf, mt); registra(s);
                printf("salva em %s\n", conf);
                motivo = "salvo"; fase = SALVO; desenha(); usleep(1200000);
                return 0;
            }
        } else if (zp <= 0) {
            if (nmarcas == 8) { memmove(marcas_x, marcas_x + 1, 7 * sizeof(int)); memmove(marcas_y, marcas_y + 1, 7 * sizeof(int)); nmarcas = 7; }
            marcas_x[nmarcas] = x; marcas_y[nmarcas] = y; nmarcas++;
        }
    }
}

static void limpa(void) {
    if (!ativa_ant && d) { if (poe_matriz(M_ant)) ativa_ant = 1; else restaura_emergencia(); }
    unlink(MARCA);
    if (d) publica(1);
}

int main(int argc, char **argv) {
    const char *e;
    dev = argc > 1 ? argv[1] : (e = getenv("CALIBRA_DEV")) && *e ? e : "silead_ts";
    arq_matriz = (e = getenv("CALIBRA_MATRIZ_ARQ")) && *e ? e : NULL;
    if ((e = getenv("CALIBRA_ESPERA")) && atoi(e) > 0) espera_s = atoi(e);
    if ((e = getenv("CALIBRA_CONFIRMA")) && atoi(e) > 0) confirma_s = atoi(e);
    if ((e = getenv("CALIBRA_CONF")) && *e) snprintf(conf, sizeof conf, "%s", e);
    else snprintf(conf, sizeof conf, "%s", access("/mnt/sd/logs", F_OK) == 0 ? "/mnt/sd/calibracao-toque.conf" : "/tmp/calibracao-toque.conf");
    if ((e = getenv("CALIBRA_LOG")) && *e) snprintf(logp, sizeof logp, "%s", e);
    else snprintf(logp, sizeof logp, "%s", access("/mnt/sd/logs", F_OK) == 0 ? "/mnt/sd/logs/calibracao.txt" : "/tmp/calibracao.txt");

    EST_TEXTO_RESPONSIVO = 1;   /* F6: est_texto com limite abrevia em vez de encolher até 8 px */
    if (getenv("CALIBRADOR_PNG")) {   /* F6 (24/12): prévia sem X. CALIBRADOR_TELA = 0 início, 1 alvos, 2 ruim, 3 confirma, 4 salvo */
        tema_carrega(); idioma_inicia("calibra-toque");
        W = getenv("CALIBRADOR_W") ? atoi(getenv("CALIBRADOR_W")) : 800; H = getenv("CALIBRADOR_H") ? atoi(getenv("CALIBRADOR_H")) : 480;
        int t = getenv("CALIBRADOR_TELA") ? atoi(getenv("CALIBRADOR_TELA")) : 0; fase = t >= 0 && t <= 4 ? t : 0;
        alvo_i = 4; media = 18.4; maximo = 41; pior = 6; restam = 12; nmarcas = 2; marcas_x[0] = W / 3; marcas_y[0] = H / 3; marcas_x[1] = W * 2 / 3; marcas_y[1] = H * 3 / 4;
        sup = cairo_image_surface_create(CAIRO_FORMAT_RGB24, W, H); cr = cairo_create(sup);
        desenha(); cairo_surface_write_to_png(sup, getenv("CALIBRADOR_PNG")); return 0;
    }
    /* instância única e sem o alternador por baixo (ele segurava o toque: o calibrador não registrava, 28/11) */
    if (system("[ $(pidof calibra-toque | wc -w) -gt 1 ]") == 0) return 0;
    if (!(d = XOpenDisplay(NULL))) { fprintf(stderr, "calibra-toque: sem DISPLAY\n"); return 2; }
    tema_carrega(); idioma_inicia("calibra-toque");
    XSetErrorHandler(erro_x); XSetIOErrorHandler(x_caiu);
    if (!arq_matriz) { a_cal = XInternAtom(d, "libinput Calibration Matrix", True); xi_dev = acha_dev(); }
    if (!le_matriz(M_ant)) { fprintf(stderr, "calibra-toque: não li a matriz de '%s'; nada foi mudado\n", dev); return 2; }
    prepara_emergencia();
    le_rotacao();

    if (pipe(tubo) == 0) { fcntl(tubo[0], F_SETFL, O_NONBLOCK); fcntl(tubo[1], F_SETFL, O_NONBLOCK); }
    struct sigaction sa; memset(&sa, 0, sizeof sa); sa.sa_handler = ao_sinal; sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL); sigaction(SIGINT, &sa, NULL); sigaction(SIGHUP, &sa, NULL);
    sa.sa_handler = ao_erro; sa.sa_flags = SA_RESETHAND;
    sigaction(SIGSEGV, &sa, NULL); sigaction(SIGBUS, &sa, NULL); sigaction(SIGABRT, &sa, NULL);
    sigaction(SIGFPE, &sa, NULL); sigaction(SIGILL, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
    atexit(limpa);

    { FILE *fc = fopen(MARCA, "w"); if (fc) { fprintf(fc, "%d\n", (int)getpid()); fclose(fc); } }   /* esconde os botões flutuantes */
    if (system("killall alternador 2>/dev/null")) { }

    int s = DefaultScreen(d); W = DisplayWidth(d, s); H = DisplayHeight(d, s);
    XSetWindowAttributes a; a.override_redirect = True; a.background_pixel = WhitePixel(d, s);
    w = XCreateWindow(d, RootWindow(d, s), 0, 0, W, H, 0, CopyFromParent, InputOutput, CopyFromParent, CWOverrideRedirect | CWBackPixel, &a);
    XClassHint ch = {(char *)"calibra-toque", (char *)"calibra-toque"}; XSetClassHint(d, w, &ch);
    XSelectInput(d, w, ButtonPressMask | ButtonReleaseMask | ExposureMask | KeyPressMask);
    XMapRaised(d, w);
    sup = cairo_xlib_surface_create(d, w, DefaultVisual(d, s), W, H); cr = cairo_create(sup);
    for (int i = 0; i < 20; i++) {   /* outro cliente pode estar com o ponteiro preso (gesto do brisa-texto) */
        if (XGrabPointer(d, w, False, ButtonPressMask | ButtonReleaseMask, GrabModeAsync, GrabModeAsync, None, None, CurrentTime) == GrabSuccess) break;
        usleep(100000);
    }
    /* teclado: Esc/Home/Voltar cancelam. Sem a captura o foco ficava no app de baixo (Matchbox) e a tecla não chegava
       (23/12, tablet). No tablet o Home físico vem pelo "teclas" (EVIOCGRAB no LRADC), que manda SIGTERM. */
    for (int i = 0; i < 10; i++) {
        if (XGrabKeyboard(d, w, False, GrabModeAsync, GrabModeAsync, CurrentTime) == GrabSuccess) break;
        usleep(100000);
    }
    XSetInputFocus(d, w, RevertToPointerRoot, CurrentTime);
    XSync(d, False);

    int rc = fluxo();
    printf("fim: %s\n", motivo);
    limpa();   /* restaura antes de soltar o X (o atexit repete sem efeito) */
    cairo_destroy(cr); cairo_surface_destroy(sup);
    XUngrabPointer(d, CurrentTime); XUngrabKeyboard(d, CurrentTime); XDestroyWindow(d, w); XCloseDisplay(d); d = NULL;
    return rc;
}
