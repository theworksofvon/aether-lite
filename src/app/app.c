#include "aether/app.h"

#include "aether/command.h"
#include "aether/fc.h"
#include "aether/protocol.h"
#include "aether/radio.h"

void aether_app_start(void)
{
    aether_protocol_init();
    aether_fc_init();
    aether_radio_init();
    aether_command_init();
}
