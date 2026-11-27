obj-m := gtx_vtuner.o

all:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) KBUILD_EXTRA_SYMBOLS="$(GTX_MEDIA_SYMBOLS)" modules

modules_install:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) modules_install

.PHONY: all clean modules_install
clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) clean
