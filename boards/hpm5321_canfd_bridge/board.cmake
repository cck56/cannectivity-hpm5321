set_property(GLOBAL PROPERTY ZEPHYR_BOARD hpm5321_canfd_bridge)

board_runner_args(jlink
  "--device=HPM5321xEGx"
  "--iface=jtag"
  "--speed=4000"
)

include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
