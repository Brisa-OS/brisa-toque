################################################################################
# calibra-toque — calibrador do toque (matriz do libinput). 2.0 23/12/2026: seguro como a troca de resolução de um PC
# (Cancelar, 20 s sem toque, Home, recusa resultado ruim, confirmação de 15 s, só o Salvar grava; restaura em qualquer
# saída). calibra-teste: teste automático (uinput/XTest; relatório /tmp/calibra-teste.txt).
################################################################################
CALIBRA_TOQUE_VERSION = 2.1
CALIBRA_TOQUE_SITE = $(BR2_EXTERNAL_AINOL_PATH)/package/calibra-toque/src
CALIBRA_TOQUE_SITE_METHOD = local
CALIBRA_TOQUE_LICENSE = GPL-3.0+
CALIBRA_TOQUE_DEPENDENCIES = xlib_libX11 xlib_libXi xlib_libXtst cairo host-pkgconf
define CALIBRA_TOQUE_BUILD_CMDS
	$(TARGET_CC) $(TARGET_CFLAGS) -std=gnu99 -O2 -Wall -Wno-format-truncation -I$(BR2_EXTERNAL_AINOL_PATH)/package/comum -o $(@D)/calibra-toque $(@D)/calibra-toque.c \
		$$($(PKG_CONFIG_HOST_BINARY) --cflags --libs cairo cairo-xlib x11 xi) -lm $(TARGET_LDFLAGS)
	$(TARGET_CC) $(TARGET_CFLAGS) -std=gnu99 -O2 -Wall -Wno-format-truncation -I$(BR2_EXTERNAL_AINOL_PATH)/package/comum -o $(@D)/calibra-teste $(@D)/calibra-teste.c \
		$$($(PKG_CONFIG_HOST_BINARY) --cflags --libs cairo x11 xtst xi) -lm $(TARGET_LDFLAGS)
endef
define CALIBRA_TOQUE_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/calibra-toque $(TARGET_DIR)/usr/bin/calibra-toque
	$(INSTALL) -D -m 0755 $(@D)/calibra-teste $(TARGET_DIR)/usr/bin/calibra-teste
	for f in $(BR2_EXTERNAL_AINOL_PATH)/package/calibra-toque/idiomas/*.txt; do \
		$(INSTALL) -D -m 0644 $$f $(TARGET_DIR)/usr/share/estacao/idiomas/$$(basename $$f .txt)/calibra-toque.txt || exit 1; \
	done
endef
$(eval $(generic-package))
