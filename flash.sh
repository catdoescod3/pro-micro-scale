arduino-cli compile --fqbn STMicroelectronics:stm32:Nucleo_64:pnum=NUCLEO_F411RE --output-dir build
st-flash --reset write build/pro_micro_scale.ino.bin 0x8000000
