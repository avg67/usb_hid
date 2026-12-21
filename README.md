## Pinbelegung für Ser-Key:

Ser_Key_TxD an IO16

Standardmäßig werden GPIO10-GPIO15 und GPIO17 als Eingänge mit Pull-Up
konfiguriert. Damit können sie nicht schweben. Mit `M0S_INIT_EXTRA_GPIO_PINS` in `usb_config.h`
können die früheren GPIO-Ausgänge aktiviert werden. GPIO16 und die onboard LEDs
bleiben unverändert.
