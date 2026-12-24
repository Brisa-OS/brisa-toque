################################################################################
# teste-toque — Teste de toque (mede o erro nas bordas e calibra a correção do driver silead; loja). 19/12/2026.
################################################################################
TESTE_TOQUE_VERSION = 2.0
TESTE_TOQUE_SITE = $(BR2_EXTERNAL_AINOL_PATH)/package/teste-toque/src
TESTE_TOQUE_SITE_METHOD = local
TESTE_TOQUE_LICENSE = GPL-3.0+
TESTE_TOQUE_DEPENDENCIES = xlib_libX11 cairo
define TESTE_TOQUE_BUILD_CMDS
	$(TARGET_CC) $(TARGET_CFLAGS) -std=gnu99 -O2 -Wall -Wno-format-truncation -I$(BR2_EXTERNAL_AINOL_PATH)/package/comum -o $(@D)/teste-toque $(@D)/teste-toque.c \
		$$($(PKG_CONFIG_HOST_BINARY) --cflags --libs cairo cairo-xlib x11) -lm $(TARGET_LDFLAGS)
endef
define TESTE_TOQUE_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/teste-toque $(TARGET_DIR)/usr/bin/teste-toque
	for f in $(BR2_EXTERNAL_AINOL_PATH)/package/teste-toque/idiomas/*.txt; do \
		$(INSTALL) -D -m 0644 $$f $(TARGET_DIR)/usr/share/estacao/idiomas/$$(basename $$f .txt)/teste-toque.txt || exit 1; \
	done
endef
$(eval $(generic-package))
