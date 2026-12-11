sudo openocd -s /usr/share/openocd/scripts \
  -f interface/stlink.cfg \
  -f target/stm32h7x.cfg \
  -c "adapter speed 1000; program build/imu_inhouse.elf verify reset exit"
