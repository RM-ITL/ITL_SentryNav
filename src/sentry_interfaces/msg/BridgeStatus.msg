# Bridge state sampled by navigation-side diagnostics.
# mode: 0=unknown, 1=serial, 2=mock.
uint8 MODE_UNKNOWN=0
uint8 MODE_SERIAL=1
uint8 MODE_MOCK=2

std_msgs/Header header
uint8 mode
bool online
bool degraded
string diagnostic
