#include "program_selector.h"

#include <assert.h>
#include <stdio.h>

/**
 * @brief 验证默认程序、循环切换和运行期间禁止切换
 */
static void test_program_selection(void)
{
    static const uint8_t expectedPrograms[7] = {3U, 4U, 5U, 6U, 0U, 1U, 2U};
    ProgramSelector instance;
    uint8_t index;

    ProgramSelector_Init(&instance, 2U);
    assert(ProgramSelector_Get(&instance) == 2U);

    /* 车辆运行时忽略Key3，防止中途更换应用程序。 */
    assert(!ProgramSelector_Next(&instance, false));
    assert(ProgramSelector_Get(&instance) == 2U);

    /* 停车时每按一次Key3前进一项，并在0..6之间循环。 */
    for (index = 0U; index < 7U; index++) {
        assert(ProgramSelector_Next(&instance, true));
        assert(ProgramSelector_Get(&instance) == expectedPrograms[index]);
    }
}

/**
 * @brief 验证非法初始程序会收敛到程序0
 */
static void test_invalid_initial_program(void)
{
    ProgramSelector instance;

    ProgramSelector_Init(&instance, 7U);
    assert(ProgramSelector_Get(&instance) == 0U);
}

int main(void)
{
    test_program_selection();
    test_invalid_initial_program();
    puts("program selector: all tests passed");
    return 0;
}
