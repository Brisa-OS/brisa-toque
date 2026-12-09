CALIBRA_TOQUE_VERSION = 1.0
CALIBRA_TOQUE_SITE = $(BR2_EXTERNAL_AINOL_PATH)/package/calibra-toque/src
CALIBRA_TOQUE_SITE_METHOD = local
CALIBRA_TOQUE_LICENSE = GPL-3.0+
CALIBRA_TOQUE_DEPENDENCIES = xlib_libX11
define CALIBRA_TOQUE_BUILD_CMDS
	$(TARGET_CC) $(TARGET_CFLAGS) -std=gnu99 -O2 -o $(@D)/calibra-toque $(@D)/calibra-toque.c $(TARGET_LDFLAGS) -lX11 -lm
endef
define CALIBRA_TOQUE_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/calibra-toque $(TARGET_DIR)/usr/bin/calibra-toque
endef
$(eval $(generic-package))
