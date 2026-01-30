#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(gimbal, LOG_LEVEL_INF);

int main(void)
{
    LOG_INF("gimbal_ecu boot");
    while (1) {
        k_sleep(K_MSEC(1000));
        LOG_INF("alive");
    }
    return 0;
}
