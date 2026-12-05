/* Host tests for regen built with REGEN_ENABLE 0 */

#include <stdio.h>
#include <string.h>

//#undef REGEN_ENABLE
//#define REGEN_ENABLE 0

#include "../Core/Src/regen.c"

#define STEP_MS 5u

static int failures = 0;
static int checks = 0;
static regen_state_t regen;

static void check_eq(long got, long want, const char *what)
{
    checks++;
    if (got != want) {
        failures++;
        printf("  FAIL: %s (got %ld want %ld)\n", what, got, want);
    }
}

static void test_passthrough(void)
{
    printf("test_passthrough\n");
    const bms_limits_t lim = {.dpl_w = 77000u, .cpl_w = 40000u, .live = 1u, .limp = 0u, .why = 0u};

    regen_init(&regen);
    check_eq(regen_update(&regen, 1500, 3000u, 0.8f, &lim, 0u, STEP_MS), 1500, "drive torque untouched");
    check_eq(regen_update(&regen, 0, 3000u, 0.0f, &lim, 0u, STEP_MS), 0,
             "no regen on foot off, CPL ignored");
    check_eq(regen.target, 0, "target is the drive torque");
    check_eq(regen.torque, 0, "torque is the drive torque");
    check_eq(regen.cut, 1, "reports cut");
    check_eq(regen.max_nm == 0.0f, 1, "regen limit stays 0 (0x55A)");
}

static void test_pack(void)
{
    printf("test_pack\n");
    uint8_t d[8];
    memset(d, 0xAA, sizeof(d));
    regen_pack_debug(&regen, d);
    for (int i = 0; i < REGEN_DEBUG_DLC; i++) {
        check_eq(d[i], 0, "frame zeroed");
    }
    for (int i = REGEN_DEBUG_DLC; i < 8; i++) {
        check_eq(d[i], 0xAA, "nothing written past dlc");
    }
}

int main(void)
{
    test_passthrough();
    test_pack();

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
