/*
 * calibra-teste — teste automático do calibra-toque 2.0 (23/12/2026; DIRETRIZ BÁSICA de 20/12).
 * Roda no tablet por SSH (DISPLAY=:0) ou no PC num Xvfb. Relatório /tmp/calibra-teste.txt, capturas em /tmp/calibra-teste/.
 *
 * SEGURANÇA (o teste NUNCA mexe no toque de verdade nem no SD):
 *  - no tablet o calibrador calibra o dispositivo VIRTUAL do teste (uinput "brisa-teste-toque"), nunca o silead_ts;
 *    sem uinput (PC), a matriz fica num arquivo (CALIBRA_MATRIZ_ARQ);
 *  - CALIBRA_CONF e CALIBRA_LOG apontam para /tmp/calibra-teste/; o /mnt/sd/calibracao-toque.conf e a matriz do
 *    silead_ts são lidos no início e conferidos no fim (passo S1/S2; se a matriz do silead_ts mudou, é restaurada).
 * Variáveis: CALIBRA_BIN (padrão calibra-toque), ROT=direita (alvos na orientação retrato, passado ao calibrador).
 */
#include "teste-toque.h"
#include <X11/XF86keysym.h>

static const char *BIN = "calibra-toque";
static char conf[300], conf_ant[320], logp[300], matarq[300];
static const char *ORIGINAL = "# conf ORIGINAL do teste (nao pode mudar sem Salvar)\n";
static const double ANT[9] = {0.98, 0.01, 0.012, -0.04, 0.985, -0.003, 0, 0, 1};
static int modo_x;          /* 1 = matriz do dispositivo virtual no X; 0 = arquivo */
static pid_t app;
static int app_rc = -99;

/* ---------- matriz do dispositivo ---------- */
static int dev_id(const char *nome) {
    int n, id = -1; XIDeviceInfo *di = XIQueryDevice(tt_d, XIAllDevices, &n);
    for (int i = 0; di && i < n; i++) if (!strcmp(di[i].name, nome) && di[i].use != XIMasterPointer && di[i].use != XIMasterKeyboard) { id = di[i].deviceid; break; }
    if (di) XIFreeDeviceInfo(di);
    return id;
}
static int mat_le_dev(const char *nome, double *m) { int id = dev_id(nome); return id >= 0 && tt_prop9(id, "libinput Calibration Matrix", m); }
static int mat_poe_dev(const char *nome, const double *m) {
    int id = dev_id(nome); if (id < 0) return 0;
    Atom a = XInternAtom(tt_d, "libinput Calibration Matrix", True), tipo; int fmt; unsigned long n, r; unsigned char *v = NULL;
    if (a == None || XIGetProperty(tt_d, id, a, 0, 9, False, AnyPropertyType, &tipo, &fmt, &n, &r, &v) != Success || !v) return 0;
    XFree(v); float f[9]; for (int i = 0; i < 9; i++) f[i] = (float)m[i];
    XIChangeProperty(tt_d, id, a, tipo, 32, PropModeReplace, (unsigned char *)f, 9); XSync(tt_d, False); return 1;
}
static int mat_le(double *m) {
    if (modo_x) return mat_le_dev(TT_DEV, m);
    FILE *f = fopen(matarq, "r"); if (!f) return 0; int k = 0; while (k < 9 && fscanf(f, "%lf", &m[k]) == 1) k++; fclose(f); return k == 9;
}
static void mat_poe(const double *m) {
    if (modo_x) { mat_poe_dev(TT_DEV, m); tt_remapeia(); return; }
    FILE *f = fopen(matarq, "w"); if (f) { for (int i = 0; i < 9; i++) fprintf(f, "%.6f ", m[i]); fprintf(f, "\n"); fclose(f); }
}
static int mat_igual(const double *a, const double *b) { for (int i = 0; i < 6; i++) if (fabs(a[i] - b[i]) > 1e-4) return 0; return 1; }
static int mat_id(const double *m) { static const double I[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; return mat_igual(m, I); }
static const char *mat_s(const double *m) { static char b[4][160]; static int k; char *o = b[k++ & 3];
    snprintf(o, 160, "%.4f %.4f %.4f %.4f %.4f %.4f", m[0], m[1], m[2], m[3], m[4], m[5]); return o; }

/* ---------- app ---------- */
static void prepara(void) {
    FILE *f = fopen(conf, "w"); if (f) { fputs(ORIGINAL, f); fclose(f); }
    unlink(conf_ant); mat_poe(ANT); unlink(tt_estado);
}
static int lanca(int espera, int confirma) {
    static char e[8][340]; int k = 0; char *env[10];
    snprintf(e[k], sizeof e[k], "CALIBRA_ESTADO=%s", tt_estado); env[k] = e[k]; k++;
    snprintf(e[k], sizeof e[k], "CALIBRA_CONF=%s", conf); env[k] = e[k]; k++;
    snprintf(e[k], sizeof e[k], "CALIBRA_LOG=%s", logp); env[k] = e[k]; k++;
    if (espera) { snprintf(e[k], sizeof e[k], "CALIBRA_ESPERA=%d", espera); env[k] = e[k]; k++; }
    if (confirma) { snprintf(e[k], sizeof e[k], "CALIBRA_CONFIRMA=%d", confirma); env[k] = e[k]; k++; }
    if (!modo_x) { snprintf(e[k], sizeof e[k], "CALIBRA_MATRIZ_ARQ=%s", matarq); env[k] = e[k]; k++; }
    const char *r = getenv("ROT"); snprintf(e[k], sizeof e[k], "CALIBRA_ROT=%s", r && *r ? r : "normal"); env[k] = e[k]; k++;
    env[k] = NULL;
    char *argv[] = {(char *)BIN, (char *)TT_DEV, NULL};
    app = tt_lanca(argv, env); tt_app = app; app_rc = -99;
    return tt_espera("fase", "inicio", 10000);
}
/* espera o app sair sozinho (ms); 1 se saiu (app_rc = código) */
static int espera_saida(int ms) {
    double fim = tt_agora() + ms / 1000.0; int st;
    while (tt_agora() < fim) {
        pid_t r = waitpid(app, &st, WNOHANG);
        if (r == app) { app_rc = WIFEXITED(st) ? WEXITSTATUS(st) : 128 + WTERMSIG(st); app = 0; tt_app = 0; return 1; }
        tt_ms(50);
    }
    return 0;
}
static void mata(void) { if (app > 0) { tt_encerra(app); app = 0; tt_app = 0; } }
static void toca(int x, int y) { if (!tt_xtest) tt_remapeia(); tt_toque(x, y); }
static int aperta(int id) { int x, y; tt_est_le(); if (!tt_zona(id, &x, &y)) return 0; toca(x, y); return 1; }
enum { Z_COMECAR = 1, Z_CANCELAR = 2, Z_REFAZER = 3, Z_SALVAR = 4 };

/* toques nos alvos: bons (±3 px) ou ruins (deslocamentos que não cabem numa matriz afim) */
static const int RUIM[9][2] = {{40, 30}, {-35, 40}, {20, 35}, {-40, 40}, {15, -40}, {40, -35}, {35, 15}, {40, -40}, {-40, -40}};
/* modo 2 (2.1, 23/12): toques "comprimidos" como no tablet — o toque cai onde a matriz do CT8 (23/12, faixa de baixo
   inalcançável) diz que o sensor estava, limitado à tela (o sensor satura na borda) */
static const double TAB[6] = {0.989922, 0.009433, 0.007221, -0.024033, 0.966929, -0.011466};
static int rot_t(void) { const char *r = getenv("ROT"); if (!r) return 0; return !strcmp(r, "direita") ? 1 : !strcmp(r, "esquerda") ? 2 : !strcmp(r, "invertida") ? 3 : 0; }
static void gira_t(double u, double v, double *x, double *y) {
    switch (rot_t()) { case 1: *x = v; *y = 1 - u; break; case 2: *x = 1 - v; *y = u; break; case 3: *x = 1 - u; *y = 1 - v; break; default: *x = u; *y = v; }
}
static void desgira_t(double x, double y, double *u, double *v) {
    switch (rot_t()) { case 1: *u = 1 - y; *v = x; break; case 2: *u = y; *v = 1 - x; break; case 3: *u = 1 - x; *v = 1 - y; break; default: *u = x; *v = y; }
}
static void comprimido(int ax, int ay, int *x, int *y) {
    double au, av, det = TAB[0] * TAB[4] - TAB[1] * TAB[3]; desgira_t((double)ax / tt_W, (double)ay / tt_H, &au, &av);
    /* sensor: linear (inversa da matriz do CT8) até 93% da altura do painel e comprimido daí até a borda, onde o
       bruto chega a 479/480 (evtest do Alan, 23/12 ~12:40: Y 14–479 com o dedo na borda) */
    double ru, rv, sx, sy, k = 0.93;
    #define INV_U(a, b) ((TAB[4] * ((a) - TAB[2]) - TAB[1] * ((b) - TAB[5])) / det)
    #define INV_V(a, b) ((-TAB[3] * ((a) - TAB[2]) + TAB[0] * ((b) - TAB[5])) / det)
    ru = INV_U(au, av);
    if (av <= k) rv = INV_V(au, av);
    else { double vk = INV_V(au, k); rv = vk + (479.0 / 480 - vk) * (av - k) / (1 - k); }
    gira_t(ru, rv, &sx, &sy);
    *x = (int)lround(sx * tt_W); *y = (int)lround(sy * tt_H);
    if (*x < 0) *x = 0;
    if (*x > tt_W - 1) *x = tt_W - 1;
    if (*y < 0) *y = 0;
    if (*y > tt_H - 1) *y = tt_H - 1;
}
/* quanto o pior dos 4 cantos brutos fica antes da borda com a matriz m (px no painel; ≤ 0 = alcança) */
static double falta_canto_t(const double *m) {
    int r = rot_t(); double Wp = r == 1 || r == 2 ? tt_H : tt_W, Hp = r == 1 || r == 2 ? tt_W : tt_H, f = -1e9;
    for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) {
        double x = m[0] * a + m[1] * b + m[2], y = m[3] * a + m[4] * b + m[5];
        double fx = a ? (1 - x) * Wp : x * Wp, fy = b ? (1 - y) * Hp : y * Hp;
        if (fx > f) f = fx;
        if (fy > f) f = fy;
    }
    return f;
}
static int toques_perdidos;
static int toca_alvos(int n, int ruim) {
    if (!tt_espera("fase", "alvos", 5000)) return 0;
    for (int i = 0; i < n; i++) {
        char v[8]; snprintf(v, sizeof v, "%d", i + 1);
        if (!tt_espera("alvo", v, 5000)) return 0;
        int ax = tt_est_int("alvo_x"), ay = tt_est_int("alvo_y");
        int dx = ruim == 1 ? RUIM[i][0] : (i * 7) % 7 - 3, dy = ruim == 1 ? RUIM[i][1] : (i * 5) % 7 - 3;
        if (ruim == 2) { int cx, cy; comprimido(ax, ay, &cx, &cy); dx = cx - ax; dy = cy - ay; }
        toca(ax + dx, ay + dy);
        /* o alvo precisa avançar (ou a fase mudar); toque perdido = anotado e repetido uma vez */
        char prox[8]; snprintf(prox, sizeof prox, "%d", i + 2);
        double fim = tt_agora() + 3; int andou = 0;
        while (tt_agora() < fim && !andou) { tt_est_le_bruto(); andou = strcmp(tt_est("alvo"), v) || strcmp(tt_est("fase"), "alvos"); if (!andou) tt_ms(60); }
        if (!andou) { tt_anota("(toque no alvo %d não registrado em 3 s; repetindo)\n", i + 1); toques_perdidos++; toca(ax + dx, ay + dy); }
    }
    return 1;
}
/* confere: matriz anterior de volta, /tmp/calibrando removido, conf intacto */
static void confere_restaurado(const char *id, const char *desc, const char *motivo_esperado) {
    double m[9] = {0}; int lm = mat_le(m); char *c = tt_le_arq(conf);
    int conf_ok = c && !strcmp(c, ORIGINAL) && !tt_existe(conf_ant);
    tt_est_le_bruto(); const char *fim = tt_est("fim");
    int ok = app_rc == 1 && lm && mat_igual(m, ANT) && !tt_existe("/tmp/calibrando") && conf_ok && !strcmp(fim, motivo_esperado);
    tt_passo(id, desc, ok, "saída %d, fim=%s, matriz %s, calibrando %s, conf %s", app_rc, fim, lm ? mat_s(m) : "?",
             tt_existe("/tmp/calibrando") ? "FICOU" : "removido", conf_ok ? "intacto" : "MUDOU");
    free(c);
}

static void ao_sair(int s) { (void)s; if (app > 0) kill(app, SIGTERM); _exit(4); }

int main(void) {
    const char *b = getenv("CALIBRA_BIN"); if (b && *b) BIN = b;
    if (!tt_inicia("calibra")) return 2;
    signal(SIGTERM, ao_sair); signal(SIGINT, ao_sair); signal(SIGHUP, ao_sair);
    snprintf(conf, sizeof conf, "%s/sd/calibracao-toque.conf", tt_dir); snprintf(conf_ant, sizeof conf_ant, "%s.anterior", conf);
    snprintf(logp, sizeof logp, "%s/calibracao.txt", tt_dir); snprintf(matarq, sizeof matarq, "%s/matriz", tt_dir);
    { char p[300]; snprintf(p, sizeof p, "%s/sd", tt_dir); mkdir(p, 0755); }
    modo_x = !tt_xtest;
    tt_anota("binário %s; matriz %s; ROT=%s\n", BIN, modo_x ? "do dispositivo virtual " TT_DEV " (X)" : "em arquivo (sem uinput)", getenv("ROT") ? getenv("ROT") : "normal");
    if (tt_existe("/tmp/calibrando")) { tt_anota("ATENÇÃO: /tmp/calibrando já existia antes do teste (outro calibrador?)\n"); }

    /* guarda do sistema de verdade */
    double real0[9]; int tem_real = mat_le_dev("silead_ts", real0);
    char *sd0 = tt_le_arq("/mnt/sd/calibracao-toque.conf");
    if (tem_real) tt_anota("silead_ts antes: %s\n", mat_s(real0));

    double m[9];
    /* C1–C2: tela inicial e Cancelar */
    prepara();
    int ok = lanca(0, 0);
    tt_png("inicio");
    char *pid = tt_le_arq("/tmp/calibrando"); int lm1 = mat_le(m);
    tt_passo("C1", "tela inicial: nada muda antes do Começar; prazos padrão 20/15 s", ok && lm1 && mat_igual(m, ANT) && pid && atoi(pid) == app
             && tt_est_int("espera") == 20 && tt_est_int("confirma") == 15,
             "fase=%s, matriz %s, calibrando pid %s, espera %s confirma %s", tt_est("fase"), mat_s(m), pid ? pid : "-", tt_est("espera"), tt_est("confirma"));
    free(pid);
    { int x, y; tt_est_le(); int z1 = tt_zona(Z_COMECAR, &x, &y), z2 = tt_zona(Z_CANCELAR, &x, &y);
      tt_passo("C2", "botões Começar e Cancelar ≥ 44 px", z1 && z2, "zonas %d %d", z1, z2); }
    long c0 = tt_cpu_ticks(app); tt_ms(3000); long c1 = tt_cpu_ticks(app);
    tt_passo("C3", "parado na tela inicial não gasta CPU", c1 - c0 <= 3, "%ld ticks em 3 s", c1 - c0);
    aperta(Z_CANCELAR);
    espera_saida(4000); confere_restaurado("C4", "Cancelar na tela inicial", "cancelado"); mata();

    /* C5: inatividade na tela inicial */
    prepara(); lanca(3, 0);
    espera_saida(8000); confere_restaurado("C5", "sem toque na tela inicial: fecha sozinho", "inatividade"); mata();

    /* C6–C7: Começar → identidade; Cancelar no meio dos alvos */
    prepara(); lanca(0, 0); aperta(Z_COMECAR);
    ok = toca_alvos(3, 0); tt_png("alvos");
    { int x, y; tt_est_le(); int z = tt_zona(Z_CANCELAR, &x, &y); int lm = mat_le(m);
      tt_passo("C6", "Começar: matriz zerada para medir, Cancelar visível nos alvos", ok && lm && mat_id(m) && z && tt_existe("/tmp/calibrando"),
               "matriz %s, alvo %s, zona Cancelar %d", mat_s(m), tt_est("alvo"), z); }
    aperta(Z_CANCELAR);
    espera_saida(4000); confere_restaurado("C7", "Cancelar no meio dos alvos: volta a anterior", "cancelado"); mata();

    /* C8: inatividade nos alvos */
    prepara(); lanca(3, 0); aperta(Z_COMECAR); toca_alvos(2, 0);
    espera_saida(8000); confere_restaurado("C8", "20 s (aqui 3 s) sem toque nos alvos: cancela e restaura", "inatividade"); mata();

    /* C9: SIGTERM nos alvos */
    prepara(); lanca(0, 0); aperta(Z_COMECAR); toca_alvos(3, 0);
    { tt_quieto(2000); double t0 = tt_agora(); kill(app, SIGTERM); int saiu = espera_saida(3000); int ms = (int)((tt_agora() - t0) * 1000);
      if (!saiu) mata();
      tt_anota("(SIGTERM: saiu em %d ms)\n", ms); }
    confere_restaurado("C9", "SIGTERM nos alvos: restaura, limpa /tmp/calibrando", "sinal"); mata();

    /* C10: tecla Home (XF86HomePage) nos alvos */
    prepara(); lanca(0, 0); aperta(Z_COMECAR); toca_alvos(2, 0);
    tt_quieto(2000); tt_tecla_ks(XF86XK_HomePage, 0);
    espera_saida(4000); confere_restaurado("C10", "tecla Home nos alvos: cancela e restaura", "tecla"); mata();

    /* C10b: Home físico no tablet = o "teclas" (EVIOCGRAB no LRADC) roda este comando quando existe /tmp/calibrando */
    prepara(); lanca(0, 0); aperta(Z_COMECAR); toca_alvos(2, 0);
    tt_quieto(2000);
    tt_roda_limpo("[ -e /tmp/calibrando ] && killall -TERM calibra-toque 2>/dev/null");
    espera_saida(4000); confere_restaurado("C10b", "botão Home físico (comando do teclas) nos alvos: cancela e restaura", "sinal"); mata();

    /* C11–C13: toques ruins → recusa → Refazer → Cancelar */
    prepara(); lanca(0, 0); aperta(Z_COMECAR);
    ok = toca_alvos(9, 1) && tt_espera("fase", "ruim", 5000); tt_png("ruim");
    { char *c = tt_le_arq(conf); double med = atof(tt_est("media")), mx = atof(tt_est("maximo")); int lm = mat_le(m);
      tt_passo("C11", "toques ruins: recusa, não aplica nem grava", ok && (med > 15 || mx > 30) && lm && mat_igual(m, ANT) && c && !strcmp(c, ORIGINAL),
               "fase=%s, média %.1f máx %.1f, matriz %s", tt_est("fase"), med, mx, mat_s(m)); free(c); }
    aperta(Z_REFAZER);
    ok = tt_espera("fase", "alvos", 4000); int lm12 = mat_le(m);
    tt_passo("C12", "Refazer após recusa: volta ao alvo 1 com a matriz zerada", ok && !strcmp(tt_est("alvo"), "1") && lm12 && mat_id(m), "fase=%s alvo=%s matriz %s", tt_est("fase"), tt_est("alvo"), mat_s(m));
    aperta(Z_CANCELAR);
    espera_saida(4000); confere_restaurado("C13", "Cancelar depois do Refazer", "cancelado"); mata();

    /* C14–C16: toques bons → confirmação → Salvar */
    prepara(); lanca(0, 0); aperta(Z_COMECAR);
    ok = toca_alvos(9, 0) && tt_espera("fase", "confirma", 5000); tt_png("confirma");
    double nova[9] = {0};
    { char *c = tt_le_arq(conf); double med = atof(tt_est("media")); int lm = mat_le(nova);
      int x, y, z = tt_zona(Z_SALVAR, &x, &y) && tt_zona(Z_REFAZER, &x, &y) && tt_zona(Z_CANCELAR, &x, &y);
      tt_passo("C14", "toques bons: aplica e pede confirmação (Salvar/Refazer/Cancelar), sem gravar ainda",
               ok && med < 15 && lm && !mat_igual(nova, ANT) && fabs(nova[0] - 1) < 0.05 && fabs(nova[4] - 1) < 0.05 && c && !strcmp(c, ORIGINAL) && z && tt_est_int("restam") <= 15 && tt_est_int("restam") >= 10,
               "média %s px, matriz nova %s, restam %s s, zonas %d", tt_est("media"), mat_s(nova), tt_est("restam"), z); free(c); }
    double falta14 = falta_canto_t(nova);
    toca(tt_W / 2, (int)(tt_H * 0.45));   /* conferir um ponto: não sai, não salva */
    tt_est_le(); tt_passo("C15", "tocar fora dos botões na confirmação só marca o ponto", !strcmp(tt_est("fase"), "confirma") && app > 0, "fase=%s", tt_est("fase"));
    aperta(Z_SALVAR);
    espera_saida(5000);
    { char *c = tt_le_arq(conf), *a = tt_le_arq(conf_ant); double ma[9] = {0}; int lm = mat_le(ma);
      char mt[64]; snprintf(mt, sizeof mt, "%.6f %.6f", nova[0], nova[1]);
      tt_est_le_bruto();
      int okc = c && strstr(c, "CalibrationMatrix") && strstr(c, mt);
      tt_passo("C16", "Salvar: grava a nova, guarda a anterior em .anterior, mantém a nova aplicada",
               app_rc == 0 && !strcmp(tt_est("fim"), "salvo") && okc && a && !strcmp(a, ORIGINAL) && lm && mat_igual(ma, nova) && !tt_existe("/tmp/calibrando"),
               "saída %d, fim=%s, conf %s, .anterior %s, matriz %s", app_rc, tt_est("fim"), okc ? "nova" : "ERRADO", a && !strcmp(a, ORIGINAL) ? "= original" : "ERRADO", mat_s(ma));
      free(c); free(a); }
    mata();

    /* C17: sem confirmação → volta à anterior */
    prepara(); lanca(0, 3); aperta(Z_COMECAR);
    ok = toca_alvos(9, 0) && tt_espera("fase", "confirma", 5000);
    { int lm = mat_le(m); tt_anota("(confirmação: matriz aplicada %s)\n", lm ? mat_s(m) : "?"); }
    espera_saida(8000); confere_restaurado("C17", "sem confirmação (15 s; aqui 3 s): volta à anterior, não grava", "sem confirmacao"); mata();

    /* C18–C19: Refazer na confirmação e SIGTERM depois */
    prepara(); lanca(0, 0); aperta(Z_COMECAR);
    ok = toca_alvos(9, 0) && tt_espera("fase", "confirma", 5000);
    aperta(Z_REFAZER);
    ok = ok && tt_espera("fase", "alvos", 4000); int lm18 = mat_le(m);
    tt_passo("C18", "Refazer na confirmação: volta aos alvos com a matriz zerada", ok && lm18 && mat_id(m), "fase=%s matriz %s", tt_est("fase"), mat_s(m));
    tt_quieto(2000); kill(app, SIGTERM); if (!espera_saida(3000)) mata();
    confere_restaurado("C19", "SIGTERM depois do Refazer", "sinal"); mata();

    /* C20: SIGTERM na confirmação (matriz nova aplicada) */
    prepara(); lanca(0, 0); aperta(Z_COMECAR);
    toca_alvos(9, 0); tt_espera("fase", "confirma", 5000);
    tt_quieto(2000); kill(app, SIGTERM); if (!espera_saida(3000)) mata();
    confere_restaurado("C20", "SIGTERM na confirmação: volta à anterior", "sinal"); mata();

    /* C22–C23 (2.1): toques comprimidos como no tablet → a matriz cobre a tela inteira, com o resíduo medido */
    prepara(); lanca(0, 0); aperta(Z_COMECAR);
    ok = toca_alvos(9, 2) && tt_espera("fase", "confirma", 5000); tt_png("comprimido");
    { double mc[9] = {0}; int lm = mat_le(mc); double fc = lm ? falta_canto_t(mc) : 99;
      tt_passo("C22", "toques comprimidos (faixa de baixo do tablet): aceita e aplica a restrição \"cobrir a tela\"",
               ok && lm && tt_est_int("cobre") == 1 && atof(tt_est("media")) <= 15,
               "fase=%s cobre=%s; resíduo médio %s px (máx %s) contra %s px (máx %s) dos mínimos quadrados puros; matriz %s",
               tt_est("fase"), tt_est("cobre"), tt_est("media"), tt_est("maximo"), tt_est("media_mq"), tt_est("maximo_mq"), lm ? mat_s(mc) : "?");
      tt_passo("C23", "bordas alcançáveis: os 4 cantos brutos mapeiam a ≤ 3 px da borda (toques bons e comprimidos)",
               lm && fc <= 3 && falta14 <= 3, "pior canto antes da borda: comprimidos %.1f px, bons %.1f px (≤ 0 = passa da borda)", fc, falta14); }
    aperta(Z_CANCELAR);
    espera_saida(4000); confere_restaurado("C24", "Cancelar depois da matriz \"cobrir a tela\": volta a anterior", "cancelado"); mata();

    tt_passo("C21", "nenhum toque perdido nos alvos", toques_perdidos == 0, "%d perdido(s)", toques_perdidos);

    /* guarda do sistema de verdade */
    mat_poe(ANT);
    if (tem_real) {
        double real1[9]; int l = mat_le_dev("silead_ts", real1); int igual = l && mat_igual(real0, real1);
        if (!igual) { mat_poe_dev("silead_ts", real0); tt_anota("silead_ts MUDOU (%s): restaurada para %s\n", l ? mat_s(real1) : "?", mat_s(real0)); }
        tt_passo("S1", "matriz do toque de verdade (silead_ts) intacta", igual, "%s", l ? mat_s(real1) : "?");
    } else tt_pula("S1", "matriz do silead_ts intacta", "sem silead_ts (PC)");
    char *sd1 = tt_le_arq("/mnt/sd/calibracao-toque.conf");
    if (sd0 || sd1) tt_passo("S2", "SD de verdade intacto (/mnt/sd/calibracao-toque.conf)", sd0 && sd1 && !strcmp(sd0, sd1), "%s", sd0 && sd1 && !strcmp(sd0, sd1) ? "igual" : "MUDOU");
    else tt_pula("S2", "SD de verdade intacto", "sem /mnt/sd (PC)");
    free(sd0); free(sd1);
    return tt_resumo();
}
