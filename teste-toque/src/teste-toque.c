/*
 * teste-toque.c — Teste de toque 2.0 (Brisa, 19/12/2026). App da loja, categoria Diagnóstico.
 * 2.0 (19/12, pedido do Alan: "difícil entender quando está ativo, se está calibrado, se está funcionando"):
 *  - tela inicial = painel de estado com 2 cartões inequívocos (Correção das bordas / Trava do aperto: selo
 *    LIGADA/DESLIGADA, frase simples, botões) e "Conferir o toque" (desenho livre). O estado é SEMPRE lido do
 *    driver (/sys/module/silead/parameters/correcao e trava) e dos arquivos do SD ao abrir e ao voltar de cada ação.
 *  - Calibrar = assistente em 3 passos com barra de progresso: 1) tocar 35 alvos (alvo atual pulsando);
 *    2) resultado com mapa verde/amarelo/vermelho e UM botão "Salvar e usar" (+ "Descartar"); 3) conferir com 9
 *    alvos → "Antes X px → Depois Y px" (Desfazer se piorou). Data e números ficam em /mnt/sd/toque-correcao.info.
 *  - Detalhes técnicos (grade, arquivos, parâmetros) só no painel "Detalhes".
 * Motor (igual à 1.1): toque lido direto do evdev do silead_ts; conversão sensor → calibração (libinput) → rotação
 * (gira-tela) → tela; tabela de correção e trava no espaço do sensor (patches linux/0004 e 0005; toque-correcao).
 * Prévia sem X: TOQUE_PNG=saida.png [TOQUE_TELA=inicio|medir|resultado|verif|final|desenho|trava|detalhes]
 *               [TOQUE_ROT=normal|direita] [TOQUE_SIM=ligada|desligada|nunca]
 */
#define _GNU_SOURCE
#include <X11/Xlib.h>
#include <cairo/cairo-xlib.h>
#include <linux/input.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <dirent.h>
#include <time.h>
#include <signal.h>
#include <sys/select.h>
#include <sys/ioctl.h>
#include "estacao.h"
#include "idioma.h"

#define NX 7
#define NY 5
#define NA (NX * NY)
#define PARAM "/sys/module/silead/parameters/correcao"
#define CONF "/mnt/sd/toque-correcao.conf"
#define MAPA "/mnt/sd/toque-mapa.csv"
#define PTRAVA "/sys/module/silead/parameters/trava"
#define CTRAVA "/mnt/sd/toque-trava.conf"
/* mesmo padrão do toque-correcao (grade 7x5 do sensor, de cima para baixo em paisagem) */
static const int TRAVA_PADRAO[NA] = {14, 14, 14, 14, 14, 14, 14,  14, 0, 0, 0, 0, 0, 14,  14, 0, 0, 0, 0, 0, 14,
                                     26, 24, 24, 24, 24, 24, 26,  30, 28, 28, 28, 28, 28, 30};

static Display *d; static Window win; static int W = 800, H = 480;
static cairo_surface_t *sup; static cairo_t *cr;
static enum { INICIO, MEDIR, RESULTADO, VERIF, FINAL, DESENHO, TRAVA, DETALHES } tela = INICIO;
#define INFO "/mnt/sd/toque-correcao.info"
static char aviso[160];

/* ---- calibração afim do X (libinput): tela_norm = M * sensor_norm ---- */
static double M[6] = {1, 0, 0, 0, 1, 0};
static int ev = -1, ax_min = 0, ax_max = 799, ay_min = 0, ay_max = 479;
static void le_matriz(void) {
    /* a do SD é a mais nova (o calibra-toque grava lá na hora; o /etc só é copiado no boot) */
    FILE *f = fopen("/mnt/sd/calibracao-toque.conf", "r"); char l[256];
    if (!f) f = fopen("/etc/X11/xorg.conf.d/99-calibracao-toque.conf", "r");
    if (!f) return;
    while (fgets(l, sizeof l, f)) { char *p = strstr(l, "CalibrationMatrix\" \"");
        if (p) sscanf(p + 20, "%lf %lf %lf %lf %lf %lf", &M[0], &M[1], &M[2], &M[3], &M[4], &M[5]); }
    fclose(f);
}
/* ---- orientação (gira-tela, estacao.conf tela_rotacao): mesma matriz que ele põe na "Coordinate Transformation
 * Matrix" do X, aplicada DEPOIS da calibração (libinput), em coordenadas normalizadas 0..1 ---- */
static int rot;   /* 0 normal, 1 direita, 2 esquerda, 3 invertida */
static void le_rotacao(void) {
    const char *r = getenv("TOQUE_ROT"); if (!r) r = conf_le("tela_rotacao", "normal");
    rot = !strcmp(r, "direita") ? 1 : !strcmp(r, "esquerda") ? 2 : !strcmp(r, "invertida") ? 3 : 0;
}
static void gira(double u, double v, double *x, double *y) {   /* painel (paisagem) → tela girada */
    switch (rot) { case 1: *x = v; *y = 1 - u; break; case 2: *x = 1 - v; *y = u; break;
                   case 3: *x = 1 - u; *y = 1 - v; break; default: *x = u; *y = v; }
}
static void desgira(double x, double y, double *u, double *v) {   /* inversa */
    switch (rot) { case 1: *u = 1 - y; *v = x; break; case 2: *u = y; *v = 1 - x; break;
                   case 3: *u = 1 - x; *v = 1 - y; break; default: *u = x; *v = y; }
}
static void sensor_p_tela(double sx, double sy, double *x, double *y) {
    double nx = (sx - ax_min) / (ax_max - ax_min), ny = (sy - ay_min) / (ay_max - ay_min), gx, gy;
    gira(M[0] * nx + M[1] * ny + M[2], M[3] * nx + M[4] * ny + M[5], &gx, &gy);
    *x = gx * W; *y = gy * H;
}
static void tela_p_sensor(double x, double y, double *sx, double *sy) {
    double pu, pv; desgira(x / W, y / H, &pu, &pv);
    double u = pu - M[2], v = pv - M[5], det = M[0] * M[4] - M[1] * M[3];
    if (fabs(det) < 1e-6) det = 1;
    double nx = (M[4] * u - M[1] * v) / det, ny = (-M[3] * u + M[0] * v) / det;
    *sx = ax_min + nx * (ax_max - ax_min); *sy = ay_min + ny * (ay_max - ay_min);
}
/* acha o /dev/input/eventN do silead_ts */
static void abre_evdev(void) {
    char p[64], nome[80];
    for (int i = 0; i < 16 && ev < 0; i++) {
        snprintf(p, sizeof p, "/dev/input/event%d", i);
        int fd = open(p, O_RDONLY | O_NONBLOCK); if (fd < 0) continue;
        if (ioctl(fd, EVIOCGNAME(sizeof nome), nome) > 0 && strstr(nome, "silead")) {
            struct input_absinfo a;
            if (!ioctl(fd, EVIOCGABS(ABS_MT_POSITION_X), &a)) { ax_min = a.minimum; ax_max = a.maximum; }
            if (!ioctl(fd, EVIOCGABS(ABS_MT_POSITION_Y), &a)) { ay_min = a.minimum; ay_max = a.maximum; }
            ev = fd;
        } else close(fd);
    }
}

/* ---- tabela de correção (grade NX x NY, nó i,j = i/(NX-1), j/(NY-1) da faixa do sensor) ---- */
static int tab[NA][2], tab_ok;   /* tab_ok: a do driver é uma grade NX x NY válida */
static int correcao_ligada(int *nx, int *ny) {
    FILE *f = fopen(PARAM, "r"); char b[2048]; int a = 0, c = 0;
    if (!f) return -1;   /* driver sem o patch */
    if (!fgets(b, sizeof b, f)) b[0] = 0;
    fclose(f);
    if (sscanf(b, "%d,%d", &a, &c) != 2 || a < 2 || c < 2) return 0;
    if (nx) *nx = a;
    if (ny) *ny = c;
    return 1;
}
static void le_tabela(void) {
    FILE *f = fopen(PARAM, "r"); char b[2048]; memset(tab, 0, sizeof tab); tab_ok = 0;
    if (!f) return;
    if (fgets(b, sizeof b, f)) {
        int v[2 + 2 * NA], n = 0; char *p = b;
        while (n < 2 + 2 * NA && *p) { v[n++] = strtol(p, &p, 10); if (*p == ',') p++; else break; }
        if (n == 2 + 2 * NA && v[0] == NX && v[1] == NY) { for (int i = 0; i < NA; i++) { tab[i][0] = v[2 + 2 * i]; tab[i][1] = v[3 + 2 * i]; } tab_ok = 1; }
    }
    fclose(f);
}

/* ---- trava do aperto ---- */
static int trv[NA], trv_mexeu;   /* grade em edição (px do sensor) */
static char trava_antes[400];   /* parâmetro do driver antes da medição (ela mede sem trava) */
/* estado: -1 indisponível, 0 desligada, 1 ligada; lê a grade (do driver; se não for 7x5, do padrão) */
static int le_trava(void) {
    int est = -1; memcpy(trv, TRAVA_PADRAO, sizeof trv);
    FILE *f = fopen(PTRAVA, "r"); char b[400];
    if (!f) return -1;
    if (fgets(b, sizeof b, f)) {
        int v[2 + NA], n = 0; char *p = b;
        while (n < 2 + NA && *p) { v[n++] = strtol(p, &p, 10); if (*p == ',') p++; else break; }
        if (n == 2 + NA && v[0] == NX && v[1] == NY) { memcpy(trv, v + 2, sizeof trv); est = 1; }
        else est = 0;
    }
    fclose(f); return est;
}
static void trava_suspende(void) {   /* antes de medir: guarda e desliga */
    trava_antes[0] = 0; FILE *f = fopen(PTRAVA, "r");
    if (!f) return;
    if (!fgets(trava_antes, sizeof trava_antes, f)) trava_antes[0] = 0;
    fclose(f); trava_antes[strcspn(trava_antes, "\n")] = 0;
    if ((f = fopen(PTRAVA, "w"))) { fputs("0\n", f); fclose(f); }
}
static void trava_restaura(void) {
    if (!trava_antes[0]) return;
    FILE *f = fopen(PTRAVA, "w"); if (f) { fprintf(f, "%s\n", trava_antes); fclose(f); }
    trava_antes[0] = 0;
}
static int trava_grava(const int *g) {
    FILE *f = fopen(CTRAVA, "w"); if (!f) return -1;
    fprintf(f, "%d,%d", NX, NY); for (int k = 0; k < NA; k++) fprintf(f, ",%d", g[k]);
    fprintf(f, "\n"); fclose(f);
    return est_sistema("toque-correcao trava-aplicar");
}
static void trava_resumo(const int *g, int j, char *o, size_t n) {   /* "0–14 px" de uma fileira */
    int mn = 999, mx = 0; for (int i = 0; i < NX; i++) { int v = g[j * NX + i]; if (v < mn) mn = v; if (v > mx) mx = v; }
    if (mx == 0) snprintf(o, n, "%s", _("sem trava"));
    else if (mn == mx) snprintf(o, n, "%d px", mx);
    else snprintf(o, n, "%d–%d px", mn, mx);
}

/* ---- medição ---- */
typedef struct { double tx, ty, px, py, rx, ry; int feito; } Alvo;   /* tela: alvo, aperto, soltura */
static Alvo al[NA]; static int atual, fora;
static int seq[NA], nseq;   /* ordem dos alvos: 35 na medição, 9 na conferência */
static const int SEQ9[9] = {0, 3, 6, 14, 17, 20, 28, 31, 34};   /* cantos, meios das bordas e centro */
static double antes9, depois9;   /* erro médio nos 9 pontos antes (medição) e depois (conferência) */
static int novo[NA][2], prop[NA];   /* prop: trava proposta (px do sensor) */
static double esc[NA];               /* escorregamento aperto → soltar de cada nó (px do sensor) */
static double err_med, err_max, der_med, der_max;
static void prepara_alvos(void) {
    for (int j = 0; j < NY; j++) for (int i = 0; i < NX; i++) {
        Alvo *a = &al[j * NX + i]; memset(a, 0, sizeof *a);
        double sx = ax_min + (double)i / (NX - 1) * (ax_max - ax_min), sy = ay_min + (double)j / (NY - 1) * (ay_max - ay_min);
        sensor_p_tela(sx, sy, &a->tx, &a->ty);
        if (a->tx < 18) a->tx = 18;
        if (a->tx > W - 18) a->tx = W - 18;
        if (a->ty < 18) a->ty = 18;
        if (a->ty > H - 18) a->ty = H - 18;
    }
    atual = 0; fora = 0; nseq = NA; for (int k = 0; k < NA; k++) seq[k] = k;
}
static void calcula(void) {
    err_med = err_max = der_med = der_max = 0;
    for (int k = 0; k < NA; k++) {
        Alvo *a = &al[k];
        double e = hypot(a->px - a->tx, a->py - a->ty), dr = hypot(a->rx - a->px, a->ry - a->py);
        err_med += e / NA; der_med += dr / NA; if (e > err_max) err_max = e;
        if (dr > der_max) der_max = dr;
        double tsx, tsy, psx, psy; tela_p_sensor(a->tx, a->ty, &tsx, &tsy); tela_p_sensor(a->px, a->py, &psx, &psy);
        int dx = (int)lround(tsx - psx), dy = (int)lround(tsy - psy);
        int base0 = tab_ok ? tab[k][0] : 0, base1 = tab_ok ? tab[k][1] : 0;
        novo[k][0] = base0 + dx; novo[k][1] = base1 + dy;
        for (int c = 0; c < 2; c++) { if (novo[k][c] > 60) novo[k][c] = 60; if (novo[k][c] < -60) novo[k][c] = -60; }
    }
    /* trava: escorregamento no espaço do sensor (vale em qualquer orientação); por nó, p90 dele e dos vizinhos + 4 */
    for (int k = 0; k < NA; k++) {
        double psx, psy, rsx, rsy; tela_p_sensor(al[k].px, al[k].py, &psx, &psy); tela_p_sensor(al[k].rx, al[k].ry, &rsx, &rsy);
        esc[k] = hypot(rsx - psx, rsy - psy);
    }
    for (int j = 0; j < NY; j++) for (int i = 0; i < NX; i++) {
        double v[9]; int n = 0;
        for (int b = -1; b <= 1; b++) for (int a = -1; a <= 1; a++) {
            int ii = i + a, jj = j + b; if (ii < 0 || jj < 0 || ii >= NX || jj >= NY) continue;
            double x = esc[jj * NX + ii]; int q = n++; while (q > 0 && v[q - 1] > x) { v[q] = v[q - 1]; q--; } v[q] = x; }
        double p90 = v[(int)ceil(0.9 * n) - 1];
        prop[j * NX + i] = p90 < 3 ? 0 : (int)fmin(40, ceil(p90) + 4);
    }
    FILE *f = fopen(MAPA, "w");
    if (f) {
        time_t t = time(NULL); char q[32]; strftime(q, sizeof q, "%d/%m/%Y %H:%M", localtime(&t));
        fprintf(f, "# Teste de toque %s; correção antes: %s; px da tela\nalvo_x,alvo_y,aperto_x,aperto_y,solta_x,solta_y,erro_px,deriva_px\n", q, tab_ok ? "ligada" : "desligada");
        for (int k = 0; k < NA; k++) { Alvo *a = &al[k];
            fprintf(f, "%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.1f,%.1f\n", a->tx, a->ty, a->px, a->py, a->rx, a->ry,
                    hypot(a->px - a->tx, a->py - a->ty), hypot(a->rx - a->px, a->ry - a->py)); }
        fclose(f);
    }
}
static int aplica(void) {   /* 0 = gravada no cartão e aceita pelo driver */
    FILE *f = fopen(CONF, "w");
    if (!f) { snprintf(aviso, sizeof aviso, "%s", _("Não consegui gravar no cartão (/mnt/sd).")); return -1; }
    fprintf(f, "%d,%d", NX, NY);
    for (int k = 0; k < NA; k++) fprintf(f, ",%d,%d", novo[k][0], novo[k][1]);
    fprintf(f, "\n"); fclose(f);
    if (est_sistema("toque-correcao aplicar") == 0) return 0;
    snprintf(aviso, sizeof aviso, "%s", _("Salva no cartão, mas o driver não aceitou (kernel sem o patch?).")); return -1;
}


/* ---- dedos (evdev, protocolo B) ---- */
#define NS 10
static struct { int id, x, y, tem, novo, x0, y0; } dedo[NS]; static int slot;
static double ult[NS][2]; static int ult_ok[NS];
static cairo_surface_t *tinta;   /* desenho livre */
static const char *COR[NS] = {"#e53935", "#1e88e5", "#43a047", "#fb8c00", "#8e24aa", "#00897b", "#6d4c41", "#3949ab", "#c0ca33", "#d81b60"};
static void desenha(void);
static void ao_apertar(int s), ao_soltar(int s), ao_mover(int s);
static void le_evdev(void) {
    struct input_event e[64]; ssize_t n;
    while ((n = read(ev, e, sizeof e)) > 0) {
        for (int i = 0; i < n / (ssize_t)sizeof e[0]; i++) {
            if (e[i].type == EV_ABS) {
                if (e[i].code == ABS_MT_SLOT) slot = e[i].value >= 0 && e[i].value < NS ? e[i].value : 0;
                else if (e[i].code == ABS_MT_TRACKING_ID) {
                    if (e[i].value < 0) { if (dedo[slot].tem) { dedo[slot].tem = 0; ao_soltar(slot); } }
                    else { dedo[slot].id = e[i].value; dedo[slot].tem = 1; dedo[slot].novo = 1; }
                } else if (e[i].code == ABS_MT_POSITION_X) dedo[slot].x = e[i].value;
                else if (e[i].code == ABS_MT_POSITION_Y) dedo[slot].y = e[i].value;
            } else if (e[i].type == EV_SYN && e[i].code == SYN_REPORT) {
                for (int s = 0; s < NS; s++) if (dedo[s].tem) {
                    if (dedo[s].novo) { dedo[s].novo = 0; dedo[s].x0 = dedo[s].x; dedo[s].y0 = dedo[s].y; ao_apertar(s); }
                    else ao_mover(s);
                }
            }
        }
    }
}
static struct timespec t_aperto;
static double ms_desde(struct timespec *a) { struct timespec b; clock_gettime(CLOCK_MONOTONIC, &b); return (b.tv_sec - a->tv_sec) * 1e3 + (b.tv_nsec - a->tv_nsec) / 1e6; }
static void ao_apertar(int s) {
    clock_gettime(CLOCK_MONOTONIC, &t_aperto);
    if (tela == DESENHO) { sensor_p_tela(dedo[s].x, dedo[s].y, &ult[s][0], &ult[s][1]); ult_ok[s] = 1; desenha(); }
}
static void ao_mover(int s) {
    if (tela != DESENHO || !ult_ok[s]) return;
    double x, y; sensor_p_tela(dedo[s].x, dedo[s].y, &x, &y);
    cairo_t *c = cairo_create(tinta); est_cor(c, COR[s], 1); cairo_set_line_width(c, 5); cairo_set_line_cap(c, CAIRO_LINE_CAP_ROUND);
    cairo_move_to(c, ult[s][0], ult[s][1]); cairo_line_to(c, x, y); cairo_stroke(c); cairo_destroy(c);
    ult[s][0] = x; ult[s][1] = y; desenha();
}
static void ao_fim_medicao(void);
static void ao_soltar(int s) {
    ult_ok[s] = 0;
    if ((tela == MEDIR || tela == VERIF) && atual < nseq) {
        if (ms_desde(&t_aperto) > 3000) {   /* segurar 3 s cancela */
            if (tela == MEDIR) trava_restaura();
            snprintf(aviso, sizeof aviso, "%s", tela == MEDIR ? _("Calibração cancelada. Nada foi mudado.") : _("Conferência pulada. A correção nova está em uso."));
            tela = INICIO; desenha(); return; }
        Alvo *a = &al[seq[atual]];
        sensor_p_tela(dedo[s].x0, dedo[s].y0, &a->px, &a->py);
        sensor_p_tela(dedo[s].x, dedo[s].y, &a->rx, &a->ry);
        if (hypot(a->px - a->tx, a->py - a->ty) > 70) { fora = 1; desenha(); return; }   /* errou o alvo: de novo */
        a->feito = 1; fora = 0;
        if (++atual == nseq) ao_fim_medicao();
        desenha();
    } else if (tela == DESENHO) desenha();
}

/* ======================================================================================================
 * 2.0 — interface: painel de estado, assistente de calibração em 3 passos, trava, desenho e detalhes
 * ====================================================================================================== */
/* ---- estado real (driver + cartão), relido a cada desenho da tela inicial ---- */
static struct { int c_disp, c_lig, c_desl_usu; char c_data[32]; double c_antes, c_depois; int t_disp, t_lig, t_pers; } E;
static const char *sim;   /* prévia: TOQUE_SIM */
static int existe(const char *p) { return access(p, F_OK) == 0; }
static int le_linha(const char *p, char *b, size_t n) {
    FILE *f = fopen(p, "r"); b[0] = 0; if (!f) return 0;
    if (!fgets(b, n, f)) b[0] = 0;
    fclose(f); b[strcspn(b, "\n")] = 0; return 1;
}
static void le_estado(void) {
    memset(&E, 0, sizeof E); E.c_antes = E.c_depois = -1;
    if (sim) {   /* prévia sem driver */
        E.c_disp = E.t_disp = 1; E.c_lig = !strcmp(sim, "ligada"); E.c_desl_usu = !strcmp(sim, "desligada");
        if (E.c_lig) { snprintf(E.c_data, sizeof E.c_data, "19/12 13:10"); E.c_antes = 7.2; E.c_depois = 2.1; }
        E.t_lig = strcmp(sim, "desligada") != 0; E.t_pers = E.c_lig; return;
    }
    int c = correcao_ligada(NULL, NULL); E.c_disp = c >= 0; E.c_lig = c > 0;
    E.c_desl_usu = !E.c_lig && existe(CONF ".desligado");
    FILE *f = fopen(INFO, "r"); char l[80];
    if (f) { while (fgets(l, sizeof l, f)) { l[strcspn(l, "\n")] = 0;
                 if (!strncmp(l, "data=", 5)) snprintf(E.c_data, sizeof E.c_data, "%s", l + 5);
                 else if (!strncmp(l, "antes=", 6)) E.c_antes = atof(l + 6);
                 else if (!strncmp(l, "depois=", 7)) E.c_depois = atof(l + 7); }
             fclose(f); }
    int t = le_trava(); E.t_disp = t >= 0; E.t_lig = t > 0;
    char b[400]; E.t_pers = le_linha(CTRAVA, b, sizeof b) && strcmp(b, "0") != 0;
}
static void grava_info(double antes, double depois) {
    FILE *f = fopen(INFO, "w"); if (!f) return;
    time_t t = time(NULL); char q[32]; strftime(q, sizeof q, "%d/%m %H:%M", localtime(&t));
    fprintf(f, "data=%s\nantes=%.1f\n", q, antes); if (depois >= 0) fprintf(f, "depois=%.1f\n", depois);
    fclose(f);
}
/* ---- texto com quebra de linha (até maxl linhas); devolve o y depois da última ---- */
static double par(const char *s, double x, double y, double maxw, double tam, int negrito, int alinh, double lh, int maxl) {
    cairo_select_font_face(cr, "DejaVu Sans", 0, negrito ? CAIRO_FONT_WEIGHT_BOLD : CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, tam * EST_FONTE);
    char lin[200] = ""; const char *p = s; int n = 0;
    while (*p && n < maxl) {
        const char *e = p; while (*e && *e != ' ') e++;
        char t[200]; snprintf(t, sizeof t, "%s%s%.*s", lin, lin[0] ? " " : "", (int)(e - p), p);
        cairo_text_extents_t te; cairo_text_extents(cr, t, &te);
        if (te.x_advance > maxw && lin[0]) { est_texto(cr, lin, x, y, tam, negrito, alinh, maxw); y += lh; n++; lin[0] = 0; continue; }
        snprintf(lin, sizeof lin, "%s", t); p = *e ? e + 1 : e;
    }
    if (lin[0] && n < maxl) { est_texto(cr, lin, x, y, tam, negrito, alinh, maxw); y += lh; }
    return y;
}
static void selo(double xr, double y, const char *txt, const char *cor) {   /* pílula colorida alinhada à direita em xr */
    cairo_select_font_face(cr, "DejaVu Sans", 0, CAIRO_FONT_WEIGHT_BOLD); cairo_set_font_size(cr, 13 * EST_FONTE);
    cairo_text_extents_t te; cairo_text_extents(cr, txt, &te); double w = te.x_advance + 28;
    est_cor(cr, cor, 1); est_ret(cr, xr - w, y, w, 30, 15); cairo_fill(cr);
    est_cor(cr, "#ffffff", 1); est_texto(cr, txt, xr - w / 2, y + 20, 13, 1, 1, 0);
}
#define CINZA "#7d8fa3"
#define VERDE "#2e9d57"
static void botao(double x, double y, double w, double h, const char *t, const char *cor, int id) {
    est_botao(cr, x, y, w, h, t, cor, 15); zona(x - 4, y - 4, w + 8, h + 8, id);
}
static void sair_voltar(const char *t, int id) {   /* sempre no alto à esquerda (o canto direito do toque é impreciso) */
    est_cor(cr, T.cartao, 1); est_ret(cr, 12, 10, 124, 48, 12); cairo_fill(cr);
    est_cor(cr, T.texto, 1); est_texto(cr, t, 74, 41, 16, 1, 1, 110); zona(4, 2, 150, 64, id);
}
/* cartão de estado: título + selo + frase + explicação + até 2 botões */
static void cartao(double x, double y, double w, double h, const char *tit, const char *st, const char *stcor,
                   const char *frase, const char *expl, const char *b1, const char *c1, int id1, const char *b2, int id2) {
    est_cartao(cr, x, y, w, h, 0);
    est_cor(cr, T.texto, 1); est_texto(cr, tit, x + 18, y + 36, 18, 1, 0, w - 190);
    selo(x + w - 16, y + 14, st, stcor);
    double yy = y + 74; est_cor(cr, T.texto, 1); yy = par(frase, x + 18, yy, w - 36, 15, 1, 0, 20, 2);
    est_cor(cr, T.texto2, 1); par(expl, x + 18, yy + 4, w - 36, 12.5, 0, 0, 17, 3);
    double by = y + h - 66, bh = 50;
    if (b1 && b2) { double w1 = (w - 48) * 0.56; botao(x + 16, by, w1, bh, b1, c1, id1); botao(x + 32 + w1, by, w - 48 - w1, bh, b2, CINZA, id2); }
    else if (b1) botao(x + 16, by, w - 32, bh, b1, c1, id1);
}
static void tela_inicio(void) {
    le_estado(); int ret = W < H;
    sair_voltar(_("‹ Sair"), 9);
    est_cor(cr, T.texto, 1); est_texto(cr, _("Teste de toque"), W / 2 + (ret ? 50 : 0), 42, 22, 1, 1, ret ? W - 300 : W - 320);
    double cw = ret ? W - 24 : (W - 36) / 2.0, ch = ret ? 232 : 236, x1 = 12, y1 = 72, x2 = ret ? 12 : 24 + cw, y2 = ret ? y1 + ch + 12 : y1;
    /* correção das bordas */
    char fr[120];
    if (!E.c_disp) cartao(x1, y1, cw, ch, _("Correção das bordas"), _("INDISPONÍVEL"), T.perigo, _("Este sistema não tem a correção."),
                          _("Atualize o tablet (Configurações → Atualizações)."), NULL, NULL, 0, NULL, 0);
    else if (E.c_lig) {
        if (E.c_data[0] && E.c_depois >= 0) snprintf(fr, sizeof fr, _("Calibrada em %s · erro %s px"), E.c_data, idioma_dec(E.c_depois, 1));
        else if (E.c_data[0] && E.c_antes >= 0) snprintf(fr, sizeof fr, _("Calibrada em %s"), E.c_data);
        else snprintf(fr, sizeof fr, "%s", _("Calibrada e em uso."));
        cartao(x1, y1, cw, ch, _("Correção das bordas"), _("✓ LIGADA"), VERDE, fr, _("Corrige o ponto do toque perto das bordas e dos cantos."),
               _("Calibrar de novo"), T.destaque, 1, _("Desligar"), 3);
    } else if (E.c_desl_usu)
        cartao(x1, y1, cw, ch, _("Correção das bordas"), _("DESLIGADA"), CINZA, _("Desligada por você."),
               _("A calibração anterior está guardada: toque em Ligar para usá-la de novo."), _("Ligar"), VERDE, 4, _("Calibrar"), 1);
    else
        cartao(x1, y1, cw, ch, _("Correção das bordas"), _("DESLIGADA"), CINZA, _("Ainda não calibrada."),
               _("Leva cerca de 1 minuto: toque nos alvos e o sistema corrige as bordas."), _("Calibrar agora"), T.destaque, 1, NULL, 0);
    /* trava do aperto */
    if (!E.t_disp) cartao(x2, y2, cw, ch, _("Trava do aperto"), _("INDISPONÍVEL"), T.perigo, _("Este sistema não tem a trava."),
                          _("Atualize o tablet (Configurações → Atualizações)."), NULL, NULL, 0, NULL, 0);
    else if (E.t_lig)
        cartao(x2, y2, cw, ch, _("Trava do aperto"), _("✓ LIGADA"), VERDE, E.t_pers ? _("Ajuste personalizado.") : _("Ajuste padrão."),
               _("Evita que o toque escorregue perto das bordas: vale o ponto onde você apertou."), _("Ajustar"), T.destaque, 40, _("Desligar"), 5);
    else
        cartao(x2, y2, cw, ch, _("Trava do aperto"), _("DESLIGADA"), CINZA, _("Desligada por você."),
               _("Evita que o toque escorregue perto das bordas: vale o ponto onde você apertou."), _("Ligar"), VERDE, 6, _("Ajustar"), 40);
    /* conferir o toque */
    double y3 = (ret ? y2 : y1) + ch + 12, h3 = ret ? 70 : 64;
    est_cartao(cr, 12, y3, W - 24, h3, 0);
    est_glifo(cr, "mao", 46, y3 + h3 / 2, 30, T.destaque, 1);
    est_cor(cr, T.texto, 1); est_texto(cr, _("Conferir o toque"), 80, y3 + h3 / 2 - 2, 16, 1, 0, W - 160);
    est_cor(cr, T.texto2, 1); est_texto(cr, _("desenhe com um ou mais dedos"), 80, y3 + h3 / 2 + 18, 12.5, 0, 0, W - 160);
    est_cor(cr, T.texto2, 1); est_texto(cr, "›", W - 44, y3 + h3 / 2 + 10, 30, 1, 1, 0); zona(12, y3, W - 24, h3, 2);
    /* detalhes (recolhidos) e aviso */
    double y4 = y3 + h3 + 12; botao(W / 2 - 110, y4, 220, 44, _("Detalhes técnicos"), CINZA, 70);
    if (aviso[0]) { est_cor(cr, T.destaque, 1); par(aviso, W / 2, y4 + 76, W - 40, 13.5, 1, 1, 18, 2); }
}
/* ---- assistente: cabeçalho de passo com barra de progresso, centrado em (cx, y) ---- */
static void cab_passo(int n, const char *t, double frac, double cx, double y, double w) {
    char b[120]; snprintf(b, sizeof b, _("Passo %d de 3 · %s"), n, t);
    est_cor(cr, T.texto, 1); est_texto(cr, b, cx, y, 17, 1, 1, w);
    est_cor(cr, T.texto2, 0.25); est_ret(cr, cx - w / 2, y + 14, w, 10, 5); cairo_fill(cr);
    if (frac > 0) { est_cor(cr, T.destaque, 1); est_ret(cr, cx - w / 2, y + 14, fmax(10, w * fmin(1, frac)), 10, 5); cairo_fill(cr); }
}
static double fase(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec % 1000 + t.tv_nsec / 1e9; }
static void tela_alvos(void) {   /* passo 1 (35 alvos) e passo 3 (conferência, 9 alvos) */
    int v = tela == VERIF; double bw = W < H ? W - 90 : 420;
    est_cor(cr, T.cartao, 0.9); est_ret(cr, W / 2 - bw / 2 - 16, H / 2 - 86, bw + 32, 150, 14); cairo_fill(cr);
    cab_passo(v ? 3 : 1, v ? _("Conferir") : _("Toque nos alvos"), (double)atual / nseq, W / 2, H / 2 - 56, bw);
    char t[80]; snprintf(t, sizeof t, _("Toque no centro do alvo vermelho  (%d de %d)"), atual + 1, nseq);
    est_cor(cr, T.texto, 1); est_texto(cr, t, W / 2, H / 2 + 6, 15, 1, 1, bw);
    est_cor(cr, fora ? T.perigo : T.texto2, 1);
    est_texto(cr, fora ? _("Ficou longe do alvo: toque de novo, bem no centro.") : _("Para sair, segure o dedo na tela por 3 segundos."),
              W / 2, H / 2 + 36, 12.5, fora, 1, bw);
    for (int q = 0; q < atual; q++) { Alvo *a = &al[seq[q]]; est_cor(cr, VERDE, 0.8); cairo_arc(cr, a->tx, a->ty, 6, 0, 2 * M_PI); cairo_fill(cr); }
    if (atual < nseq) { Alvo *a = &al[seq[atual]]; double p = 0.5 + 0.5 * sin(fase() * 6.0);
        est_cor(cr, T.fundo1, 1); cairo_arc(cr, a->tx, a->ty, 30, 0, 2 * M_PI); cairo_fill(cr);
        est_cor(cr, T.perigo, 0.25 + 0.3 * p); cairo_arc(cr, a->tx, a->ty, 16 + 10 * p, 0, 2 * M_PI); cairo_fill(cr);
        est_cor(cr, T.perigo, 1); cairo_set_line_width(cr, 2.5); cairo_arc(cr, a->tx, a->ty, 14, 0, 2 * M_PI); cairo_stroke(cr);
        cairo_move_to(cr, a->tx - 24, a->ty); cairo_line_to(cr, a->tx + 24, a->ty);
        cairo_move_to(cr, a->tx, a->ty - 24); cairo_line_to(cr, a->tx, a->ty + 24); cairo_stroke(cr);
        cairo_arc(cr, a->tx, a->ty, 3.5, 0, 2 * M_PI); cairo_fill(cr); }
}
static const char *cor_erro(double e) { return e < 6 ? VERDE : e < 12 ? "#f2a900" : "#e53935"; }
static int com_trava = 1;   /* passo 2: aplicar também a trava sugerida */
static void mapa(double mx, double my, double mw, double mh, int usa_erro) {   /* tela em miniatura com os 35 pontos */
    est_cor(cr, T.cartao, 1); est_ret(cr, mx, my, mw, mh, 12); cairo_fill(cr);
    est_cor(cr, T.texto2, 0.35); cairo_set_line_width(cr, 1.5); est_ret(cr, mx + 0.5, my + 0.5, mw - 1, mh - 1, 12); cairo_stroke(cr);
    for (int k = 0; k < NA; k++) { Alvo *a = &al[k];
        double x = mx + 16 + a->tx / W * (mw - 32), y = my + 16 + a->ty / H * (mh - 32), e = hypot(a->px - a->tx, a->py - a->ty);
        if (usa_erro) { est_cor(cr, cor_erro(e), 1); cairo_arc(cr, x, y, 6 + fmin(e, 30) * 0.25, 0, 2 * M_PI); cairo_fill(cr); }
        else { int v = trv[k]; est_cor(cr, v ? T.destaque : T.texto2, v ? 0.35 + 0.6 * fmin(1, v / 40.0) : 0.5);
               cairo_arc(cr, x, y, 3 + v * 0.35, 0, 2 * M_PI); cairo_fill(cr); } }
}
static void legenda(double x, double y, double w) {
    const char *t[3] = {N_("bom"), N_("razoável"), N_("ruim")}, *c[3] = {VERDE, "#f2a900", "#e53935"};
    double cx = x + w / 2 - 150;
    for (int i = 0; i < 3; i++) { est_cor(cr, c[i], 1); cairo_arc(cr, cx + i * 105, y - 5, 7, 0, 2 * M_PI); cairo_fill(cr);
        est_cor(cr, T.texto2, 1); est_texto(cr, _(t[i]), cx + i * 105 + 12, y, 12.5, 0, 0, 85); }
}
static void tela_resultado(void) {
    int ret = W < H;
    cab_passo(2, _("Resultado"), 2 / 3.0, W / 2, 34, ret ? W - 60 : 500);
    double mx, my, mw, mh, rx, ry, rw;
    if (ret) { mw = 200; mh = 330; mx = W / 2 - mw / 2; my = 70; rx = 20; ry = my + mh + 66; rw = W - 40; }
    else { mw = 360; mh = 216; mx = 20; my = 72; rx = 400; ry = 96; rw = W - 420; }
    mapa(mx, my, mw, mh, 1); legenda(mx, my + mh + 24, mw);
    char b[80]; snprintf(b, sizeof b, _("Erro médio: %s px"), idioma_dec(err_med, 1));
    est_cor(cr, T.texto, 1); est_texto(cr, b, rx, ry, 21, 1, 0, rw);
    snprintf(b, sizeof b, _("Pior ponto: %s px"), idioma_dec(err_max, 0));
    est_cor(cr, T.texto2, 1); est_texto(cr, b, rx, ry + 28, 14, 0, 0, rw);
    est_cor(cr, T.texto2, 1); double yy = par(_("Ao salvar, os pontos amarelos e vermelhos são corrigidos. Depois você confere com 9 toques."), rx, ry + 54, rw, 12.5, 0, 0, 17, 3);
    if (E.t_disp) {   /* caixa de marcar: também a trava */
        double cy = yy + 4; est_cor(cr, com_trava ? T.destaque : T.texto2, 1); cairo_set_line_width(cr, 2.5);
        est_ret(cr, rx, cy, 30, 30, 7); if (com_trava) cairo_fill(cr); else cairo_stroke(cr);
        if (com_trava) { est_cor(cr, "#ffffff", 1); cairo_move_to(cr, rx + 7, cy + 15); cairo_line_to(cr, rx + 13, cy + 22); cairo_line_to(cr, rx + 24, cy + 8); cairo_stroke(cr); }
        est_cor(cr, T.texto, 1); par(_("Ajustar também a trava do aperto (recomendado)"), rx + 42, cy + 20, rw - 42, 13.5, 0, 0, 18, 2);
        zona(rx - 4, cy - 8, rw + 8, 50, 23); yy = cy + 56;
    }
    double by = ret ? H - 128 : fmax(yy + 6, H - 130);
    botao(rx, by, rw, 56, _("Salvar e usar"), VERDE, 21); botao(rx, by + 66, rw, 48, _("Descartar"), CINZA, 20);
}
static void tela_final(void) {
    int ret = W < H; double w = ret ? W - 40 : 520, x = W / 2 - w / 2;
    cab_passo(3, _("Pronto"), 1, W / 2, 50, w);
    int melhor = depois9 <= antes9 * 0.9, pior = depois9 > antes9 * 1.1 + 0.5;
    est_cartao(cr, x, 96, w, 150, 0);
    est_cor(cr, T.texto2, 1); est_texto(cr, _("Antes"), x + w * 0.22, 138, 14, 0, 1, w * 0.4);
    est_texto(cr, _("Depois"), x + w * 0.78, 138, 14, 0, 1, w * 0.4);
    char a[32], d[32]; snprintf(a, sizeof a, "%s px", idioma_dec(antes9, 1)); snprintf(d, sizeof d, "%s px", idioma_dec(depois9, 1));
    est_cor(cr, T.texto, 1); est_texto(cr, a, x + w * 0.22, 186, 30, 1, 1, w * 0.4);
    est_cor(cr, melhor ? VERDE : pior ? T.perigo : T.texto, 1); est_texto(cr, d, x + w * 0.78, 186, 30, 1, 1, w * 0.4);
    est_cor(cr, T.texto2, 1); est_texto(cr, "→", x + w / 2, 182, 30, 1, 1, 0);
    est_cor(cr, T.texto2, 1); est_texto(cr, _("erro médio do toque"), x + w / 2, 228, 12.5, 0, 1, w - 20);
    const char *msg = melhor ? _("✓ O toque ficou mais preciso. A correção está ligada.")
                    : pior ? _("O toque piorou. Toque em Desfazer para voltar ao que era antes.")
                           : _("O toque ficou parecido com o de antes. A correção está ligada.");
    est_cor(cr, melhor ? VERDE : pior ? T.perigo : T.texto, 1); par(msg, W / 2, 290, w, 15, 1, 1, 21, 3);
    double by = ret ? H - 190 : H - 150;
    botao(x, by, w, 56, _("Concluir"), pior ? CINZA : VERDE, 25); botao(x, by + 66, w, 50, _("Desfazer"), pior ? T.perigo : CINZA, 24);
}
/* nome de uma fileira da grade (sensor) pela posição dela na tela, na orientação atual */
static const char *faixa_nome(int j) {
    double x, y, sx = ax_min + 0.5 * (ax_max - ax_min), sy = ay_min + (double)j / (NY - 1) * (ay_max - ay_min);
    sensor_p_tela(sx, sy, &x, &y);
    static const char *V[5] = {N_("Borda de cima"), N_("Perto de cima"), N_("Meio"), N_("Perto de baixo"), N_("Borda de baixo")};
    static const char *L[5] = {N_("Borda esquerda"), N_("Perto da esquerda"), N_("Meio"), N_("Perto da direita"), N_("Borda direita")};
    if (rot == 1 || rot == 2) { int k = (int)lround(x / W * 4); return _(L[k < 0 ? 0 : k > 4 ? 4 : k]); }
    int k = (int)lround(y / H * 4); return _(V[k < 0 ? 0 : k > 4 ? 4 : k]);
}
static void tela_trava(void) {
    int ret = W < H;
    sair_voltar(_("‹ Voltar"), 63);
    est_cor(cr, T.texto, 1); est_texto(cr, _("Trava do aperto"), W / 2 + 50, 42, 20, 1, 1, W - 320);
    est_cor(cr, T.texto2, 1); par(_("Quanto maior o número, mais o toque fica parado no ponto onde você apertou. Use − e + em cada faixa da tela."),
                                  W / 2, 84, W - 40, 12.5, 0, 1, 17, 2);
    double mw = ret ? 180 : 260, mh = ret ? 300 : 156, mx = ret ? W / 2 - mw / 2 : 20, my = 120;
    /* mapa: pontos maiores onde a trava é maior */
    mapa(mx, my, mw, mh, 0);
    double rx0 = ret ? 16 : 300, rw = ret ? W - 32 : W - 316, ry0 = ret ? my + mh + 14 : 116, rh = ret ? 54 : 56;
    /* fileiras na ordem da tela (de cima para baixo / da esquerda para a direita) */
    int ord[NY]; for (int j = 0; j < NY; j++) ord[j] = j;
    if (rot == 2 || rot == 3) for (int j = 0; j < NY; j++) ord[j] = NY - 1 - j;
    for (int q = 0; q < NY; q++) {
        int j = ord[q]; double y = ry0 + q * rh; char v[24]; trava_resumo(trv, j, v, sizeof v);
        est_cor(cr, T.texto, 1); est_texto(cr, faixa_nome(j), rx0, y + rh / 2 - 2, 14, 1, 0, rw - 190);
        est_cor(cr, T.texto2, 1); est_texto(cr, v, rx0, y + rh / 2 + 15, 12, 0, 0, rw - 190);
        est_botao(cr, rx0 + rw - 176, y + 4, 60, rh - 8, "−", "#5b7894", 20); zona(rx0 + rw - 184, y, 76, rh, 41 + j);
        est_botao(cr, rx0 + rw - 60, y + 4, 60, rh - 8, "+", "#5b7894", 20); zona(rx0 + rw - 68, y, 76, rh, 51 + j);
    }
    double by = ret ? ry0 + NY * rh + 14 : ry0 + NY * rh + 12, bw = ret ? (W - 44) / 2 : (rw - 12) / 2, bx = ret ? 16 : rx0;
    botao(bx, by, bw, 52, _("Salvar"), VERDE, 60); botao(bx + bw + 12, by, bw, 52, _("Voltar ao padrão"), CINZA, 61);
    if (aviso[0]) { est_cor(cr, T.destaque, 1); par(aviso, W / 2, by + 80, W - 40, 13, 1, 1, 17, 2); }
}
static void tela_detalhes(void) {
    sair_voltar(_("‹ Voltar"), 80);
    est_cor(cr, T.texto, 1); est_texto(cr, _("Detalhes técnicos"), W / 2 + 50, 42, 20, 1, 1, W - 320);
    char p1[600], p2[400], l[700]; double y = 92, w = W - 40;
    if (!le_linha(PARAM, p1, sizeof p1)) snprintf(p1, sizeof p1, "%s", _("(sem o parâmetro: kernel sem o patch 0004)"));
    if (!le_linha(PTRAVA, p2, sizeof p2)) snprintf(p2, sizeof p2, "%s", _("(sem o parâmetro: kernel sem o patch 0005)"));
    const char *ori[4] = {N_("normal (paisagem)"), N_("direita (retrato)"), N_("esquerda (retrato)"), N_("invertida")};
    est_cor(cr, T.texto, 1);
    snprintf(l, sizeof l, _("Correção no driver (grade 7×5, deslocamentos x,y por ponto, em unidades do sensor): %s"), p1); y = par(l, 20, y, w, 11.5, 0, 0, 16, 6) + 8;
    snprintf(l, sizeof l, _("Trava no driver (raio por ponto, unidades do sensor): %s"), p2); y = par(l, 20, y, w, 11.5, 0, 0, 16, 4) + 8;
    snprintf(l, sizeof l, _("Arquivos: %s (%s), %s (%s), %s (%s)"), CONF, existe(CONF) ? _("existe") : existe(CONF ".desligado") ? _("desligado") : _("não existe"),
             CTRAVA, existe(CTRAVA) ? _("existe") : _("padrão"), INFO, existe(INFO) ? _("existe") : _("não existe")); y = par(l, 20, y, w, 11.5, 0, 0, 16, 3) + 8;
    snprintf(l, sizeof l, _("Mapa da última medição: %s (erro e deslize de cada alvo)"), MAPA); y = par(l, 20, y, w, 11.5, 0, 0, 16, 2) + 8;
    snprintf(l, sizeof l, _("Calibração da tela (libinput): %.3f %.3f %.3f %.3f %.3f %.3f"), M[0], M[1], M[2], M[3], M[4], M[5]); y = par(l, 20, y, w, 11.5, 0, 0, 16, 2) + 8;
    snprintf(l, sizeof l, _("Orientação: %s · Toque: %s (faixa %d–%d × %d–%d)"), _(ori[rot]), ev >= 0 ? "silead_ts" : _("não encontrado"), ax_min, ax_max, ay_min, ay_max);
    y = par(l, 20, y, w, 11.5, 0, 0, 16, 2) + 8;
    est_cor(cr, T.texto2, 1); par(_("Linha de comando: toque-correcao estado | aplicar | desligar | trava-padrao"), 20, y, w, 11.5, 0, 0, 16, 2);
}
static void tela_desenho(void) {
    cairo_set_source_surface(cr, tinta, 0, 0); cairo_paint(cr);
    int n = 0; for (int s = 0; s < NS; s++) if (dedo[s].tem) { n++;
        double x, y; sensor_p_tela(dedo[s].x, dedo[s].y, &x, &y); est_cor(cr, COR[s], 0.35); cairo_arc(cr, x, y, 26, 0, 2 * M_PI); cairo_fill(cr); }
    sair_voltar(_("‹ Voltar"), 31);
    est_cor(cr, T.cartao, 1); est_ret(cr, 148, 10, 124, 48, 12); cairo_fill(cr);
    est_cor(cr, T.texto, 1); est_texto(cr, _("Limpar"), 210, 41, 16, 1, 1, 110); zona(144, 2, 136, 64, 30);
    char t[48]; snprintf(t, sizeof t, _n("%d dedo na tela", "%d dedos na tela", n), n);
    est_cor(cr, T.texto2, 1); est_texto(cr, n ? t : _("Desenhe com um ou mais dedos"), (280 + W) / 2.0, 41, 14, 1, 1, W - 300);
}
static void desenha(void) {
    cairo_push_group(cr); zonas_limpa();
    est_cor(cr, T.fundo1, 1); cairo_paint(cr);
    switch (tela) {
    case INICIO: tela_inicio(); break;
    case MEDIR: case VERIF: tela_alvos(); break;
    case RESULTADO: tela_resultado(); break;
    case FINAL: tela_final(); break;
    case TRAVA: tela_trava(); break;
    case DETALHES: tela_detalhes(); break;
    case DESENHO: tela_desenho(); break;
    }
    cairo_pop_group_to_source(cr); cairo_paint(cr); cairo_surface_flush(sup); if (d) XFlush(d);
}

/* ---- passos do assistente ---- */
static char prev_conf[2048], prev_desl[2048], prev_trava[400], prev_info[256]; static int tinha_conf, tinha_trava, tinha_info, tinha_desl;
static void guarda_anterior(void) {
    tinha_conf = le_linha(CONF, prev_conf, sizeof prev_conf); tinha_trava = le_linha(CTRAVA, prev_trava, sizeof prev_trava);
    tinha_desl = le_linha(CONF ".desligado", prev_desl, sizeof prev_desl);
    FILE *f = fopen(INFO, "r"); tinha_info = f != NULL; prev_info[0] = 0;
    if (f) { size_t n = fread(prev_info, 1, sizeof prev_info - 1, f); prev_info[n] = 0; fclose(f); }
}
static void escreve(const char *p, const char *s) { FILE *f = fopen(p, "w"); if (f) { fputs(s, f); if (s[0] && s[strlen(s) - 1] != '\n') fputc('\n', f); fclose(f); } }
static void desfaz(void) {
    if (tinha_conf) { escreve(CONF, prev_conf); est_sistema("toque-correcao aplicar"); }
    else { est_sistema("toque-correcao desligar"); if (tinha_desl) escreve(CONF ".desligado", prev_desl); else unlink(CONF ".desligado"); }
    if (tinha_trava) escreve(CTRAVA, prev_trava); else unlink(CTRAVA);
    est_sistema("toque-correcao trava-aplicar");
    if (tinha_info) escreve(INFO, prev_info); else unlink(INFO);
}
static double media9(void) { double m = 0; for (int q = 0; q < 9; q++) { Alvo *a = &al[SEQ9[q]]; m += hypot(a->px - a->tx, a->py - a->ty) / 9; } return m; }
static void ao_fim_medicao(void) {
    if (tela == MEDIR) { trava_restaura(); calcula(); antes9 = media9(); com_trava = 1; le_estado(); tela = RESULTADO; }
    else { depois9 = media9(); grava_info(err_med, depois9); tela = FINAL; }
}
static void inicia_verif(void) {
    tela = VERIF; atual = 0; fora = 0; nseq = 9; for (int q = 0; q < 9; q++) { seq[q] = SEQ9[q]; al[SEQ9[q]].feito = 0; }
}

static void ao_sinal(int sg) { (void)sg; trava_restaura(); unlink("/tmp/calibrando"); _exit(0); }   /* morto no meio da medição */
static void limpa_tinta(void) { cairo_t *c = cairo_create(tinta); est_cor(c, T.fundo1, 1); cairo_paint(c); cairo_destroy(c); }

static void toque(int z) {
    switch (z) {
    case 1: aviso[0] = 0; le_tabela(); trava_suspende(); prepara_alvos(); tela = MEDIR; break;
    case 2: aviso[0] = 0; limpa_tinta(); tela = DESENHO; break;
    case 3: est_sistema("toque-correcao desligar"); snprintf(aviso, sizeof aviso, "%s", _("Correção desligada. A calibração ficou guardada.")); break;
    case 4: rename(CONF ".desligado", CONF); snprintf(aviso, sizeof aviso, "%s", est_sistema("toque-correcao aplicar") == 0 ? _("Correção ligada de novo.") : _("Não consegui ligar a correção.")); break;
    case 5: est_sistema("toque-correcao trava-desligar"); snprintf(aviso, sizeof aviso, "%s", _("Trava desligada.")); break;
    case 6: est_sistema("toque-correcao trava-padrao"); snprintf(aviso, sizeof aviso, "%s", _("Trava ligada (ajuste padrão).")); break;
    case 9: trava_restaura(); unlink("/tmp/calibrando"); exit(0);
    case 20: tela = INICIO; snprintf(aviso, sizeof aviso, "%s", _("Calibração descartada. Nada foi mudado.")); break;
    case 21: guarda_anterior();
        if (aplica() != 0) { desfaz(); tela = INICIO; break; }   /* aviso já diz o motivo */
        if (com_trava && E.t_disp) trava_grava(prop);
        grava_info(err_med, -1); aviso[0] = 0; inicia_verif(); break;
    case 23: com_trava = !com_trava; break;
    case 24: desfaz(); tela = INICIO; snprintf(aviso, sizeof aviso, "%s", _("Desfeito: voltou ao que era antes da calibração.")); break;
    case 25: tela = INICIO; aviso[0] = 0; break;
    case 40: aviso[0] = 0; if (le_trava() < 0) { snprintf(aviso, sizeof aviso, "%s", _("Este sistema não tem a trava.")); break; } trv_mexeu = 0; tela = TRAVA; break;
    case 41: case 42: case 43: case 44: case 45: case 51: case 52: case 53: case 54: case 55: {
        int j = (z % 10) - 1, dlt = z < 50 ? -2 : 2;
        for (int i = 0; i < NX; i++) { int *v = &trv[j * NX + i]; *v += dlt; if (*v < 0) *v = 0; if (*v > 40) *v = 40; }
        trv_mexeu = 1; aviso[0] = 0; break; }
    case 60: snprintf(aviso, sizeof aviso, "%s", trava_grava(trv) == 0 ? _("Trava salva e em uso.") : _("Não consegui salvar a trava.")); trv_mexeu = 0; break;
    case 61: est_sistema("toque-correcao trava-padrao"); le_trava(); trv_mexeu = 0; snprintf(aviso, sizeof aviso, "%s", _("Trava de volta ao ajuste padrão.")); break;
    case 63: tela = INICIO; snprintf(aviso, sizeof aviso, "%s", trv_mexeu ? _("As mudanças da trava não foram salvas.") : ""); break;
    case 70: tela = DETALHES; break;
    case 80: tela = INICIO; break;
    case 30: limpa_tinta(); break;
    case 31: tela = INICIO; break;
    }
    desenha();
}

int main(void) {
    if (getenv("TOQUE_PNG")) {   /* prévia */
        tema_carrega(); idioma_inicia("teste-toque"); le_rotacao(); sim = getenv("TOQUE_SIM"); if (!sim) sim = "nunca";
        if (rot == 1 || rot == 2) { W = 480; H = 800; }
        sup = cairo_image_surface_create(CAIRO_FORMAT_RGB24, W, H); cr = cairo_create(sup); tinta = cairo_image_surface_create(CAIRO_FORMAT_RGB24, W, H);
        const char *t = getenv("TOQUE_TELA"); prepara_alvos(); le_estado();
        for (int k = 0; k < NA; k++) { int b = al[k].ty > H - 80 || al[k].tx > W - 60; al[k].px = al[k].tx + (b ? 6 : 2); al[k].py = al[k].ty + (b ? -18 : 3) + (k % 5 == 0 ? 9 : 0);
            al[k].rx = al[k].px; al[k].ry = al[k].py + (b ? 14 : 1); }
        if (t && !strcmp(t, "medir")) { tela = MEDIR; atual = 12; }
        else if (t && !strcmp(t, "verif")) { inicia_verif(); atual = 4; }
        else if (t && !strcmp(t, "resultado")) { tela = RESULTADO; err_med = 7.2; err_max = 19; }
        else if (t && !strcmp(t, "final")) { tela = FINAL; antes9 = 7.2; depois9 = 2.1; }
        else if (t && !strcmp(t, "desenho")) { tela = DESENHO; limpa_tinta(); }
        else if (t && !strcmp(t, "trava")) { tela = TRAVA; memcpy(trv, TRAVA_PADRAO, sizeof trv); }
        else if (t && !strcmp(t, "detalhes")) tela = DETALHES;
        if (getenv("TOQUE_AVISO")) snprintf(aviso, sizeof aviso, "%s", getenv("TOQUE_AVISO"));
        desenha(); cairo_surface_write_to_png(sup, getenv("TOQUE_PNG")); return 0;
    }
    if (!(d = XOpenDisplay(NULL))) return 1;
    if (est_ja_aberto(d, "teste-toque")) return 0;
    tema_carrega(); idioma_inicia("teste-toque");
    int s = DefaultScreen(d); W = DisplayWidth(d, s); H = DisplayHeight(d, s);
    le_matriz(); abre_evdev(); le_rotacao();
    signal(SIGTERM, ao_sinal); signal(SIGINT, ao_sinal); signal(SIGHUP, ao_sinal);
    XSetWindowAttributes a = {0}; a.override_redirect = True;
    win = XCreateWindow(d, RootWindow(d, s), 0, 0, W, H, 0, CopyFromParent, InputOutput, CopyFromParent, CWOverrideRedirect, &a);
    est_janela_app(d, win, _("Teste de toque"), "teste-toque");
    XSelectInput(d, win, ExposureMask | ButtonPressMask | ButtonReleaseMask);
    { FILE *fc = fopen("/tmp/calibrando", "w"); if (fc) fclose(fc); }   /* esconde os botões flutuantes */
    XMapRaised(d, win);
    XGrabPointer(d, win, False, ButtonPressMask | ButtonReleaseMask, GrabModeAsync, GrabModeAsync, None, None, CurrentTime);
    sup = cairo_xlib_surface_create(d, win, DefaultVisual(d, s), W, H); cr = cairo_create(sup);
    tinta = cairo_image_surface_create(CAIRO_FORMAT_RGB24, W, H); limpa_tinta();
    if (ev < 0) snprintf(aviso, sizeof aviso, "%s", _("Não achei o toque da tela: a calibração não vai funcionar."));
    int xf = ConnectionNumber(d), alvo = -1;
    for (;;) {
        while (XPending(d)) {
            XEvent e; XNextEvent(d, &e);
            if (e.type == Expose && !e.xexpose.count) desenha();
            /* botões pelo X (zona no aperto e na soltura: igual ao resto do sistema). Nos alvos, só o evdev conta. */
            else if (e.type == ButtonPress && tela != MEDIR && tela != VERIF) alvo = zona_em(e.xbutton.x, e.xbutton.y);
            else if (e.type == ButtonRelease && tela != MEDIR && tela != VERIF) {
                int z = zona_em(e.xbutton.x, e.xbutton.y);
                if (z >= 0 && z == alvo && !(z == 1 && ev < 0)) toque(z);
                alvo = -1;
            }
        }
        fd_set fs; FD_ZERO(&fs); FD_SET(xf, &fs); if (ev >= 0) FD_SET(ev, &fs);
        struct timeval tv = {0, 60000};   /* alvo pulsando: só enquanto há alvos na tela */
        int anim = tela == MEDIR || tela == VERIF;
        int r = select((ev > xf ? ev : xf) + 1, &fs, NULL, NULL, anim ? &tv : NULL);
        if (r > 0 && ev >= 0 && FD_ISSET(ev, &fs)) le_evdev();
        else if (r == 0 && anim) desenha();
    }
}
