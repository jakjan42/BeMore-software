obj-m += gpio_vbus.o

KDIR ?= /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules
clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean

install: all
	sudo insmod gpio_vbus.ko
uninstall:
	sudo rmmod gpio_vbus
