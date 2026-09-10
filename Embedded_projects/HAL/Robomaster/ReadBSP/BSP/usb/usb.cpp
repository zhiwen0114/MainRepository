#include "usb.hpp"

__attribute__((section(".axi_bss")))
std::array<usb, usbConfig::MAX_INSTANCE> usb::_usb_instance_table{};