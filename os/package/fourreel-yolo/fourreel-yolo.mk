FOURREEL_YOLO_VERSION = 837db8e992815ff8647eadb709f07067f4bc3a71
FOURREEL_YOLO_SITE = https://raw.githubusercontent.com/airockchip/rknn_model_zoo/$(FOURREEL_YOLO_VERSION)/3rdparty/rknpu2/Linux/armhf-uclibc
FOURREEL_YOLO_SOURCE = librknnmrt.so
FOURREEL_YOLO_MODEL_SITE = https://raw.githubusercontent.com/LuckfoxTECH/luckfox_pico_rknn_example/16ef54a2ad56211287d6064d5a5cd52570f50746/example/luckfox_pico_yolov5/model
FOURREEL_YOLO_EXTRA_DOWNLOADS = \
	https://raw.githubusercontent.com/airockchip/rknn_model_zoo/$(FOURREEL_YOLO_VERSION)/3rdparty/rknpu2/include/rknn_api.h \
	$(FOURREEL_YOLO_MODEL_SITE)/yolov5.rknn \
	$(FOURREEL_YOLO_MODEL_SITE)/coco_80_labels_list.txt
FOURREEL_YOLO_LICENSE = Proprietary (RKNN runtime and model)
FOURREEL_YOLO_REDISTRIBUTE = NO

define FOURREEL_YOLO_EXTRACT_CMDS
	$(INSTALL) -m 0644 $(FOURREEL_YOLO_DL_DIR)/rknn_api.h $(@D)/rknn_api.h
endef

define FOURREEL_YOLO_BUILD_CMDS
	$(TARGET_CC) $(TARGET_CFLAGS) $(TARGET_LDFLAGS) -std=gnu11 -Wall -Wextra \
		-I$(@D) -Wl,--export-dynamic $(FOURREEL_YOLO_PKGDIR)/yolo-worker.c \
		$(FOURREEL_YOLO_PKGDIR)/rknn-compat.c -ldl -lm -o $(@D)/4reel-yolo
endef

define FOURREEL_YOLO_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/4reel-yolo $(TARGET_DIR)/usr/libexec/4reel-yolo
	$(INSTALL) -D -m 0644 $(FOURREEL_YOLO_DL_DIR)/librknnmrt.so $(TARGET_DIR)/usr/lib/4reel-yolo/librknnmrt.so
	$(INSTALL) -D -m 0644 $(FOURREEL_YOLO_DL_DIR)/yolov5.rknn $(TARGET_DIR)/usr/share/4reel-yolo/yolov5.rknn
	$(INSTALL) -D -m 0644 $(FOURREEL_YOLO_PKGDIR)/yolov5n-320.rknn $(TARGET_DIR)/usr/share/4reel-yolo/yolov5n-320.rknn
	$(INSTALL) -D -m 0644 $(FOURREEL_YOLO_DL_DIR)/coco_80_labels_list.txt $(TARGET_DIR)/usr/share/4reel-yolo/labels.txt
endef

$(eval $(generic-package))
