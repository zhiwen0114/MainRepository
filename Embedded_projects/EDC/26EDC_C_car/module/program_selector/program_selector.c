/**
 ******************************************************************************
 * @file    program_selector.c
 * @author  Xun Wei
 * @brief   七项应用程序选择器实现
 ******************************************************************************
 */

#include "program_selector.h"

#include <stddef.h>

void ProgramSelector_Init(ProgramSelector *instance, uint8_t initialProgram)
{
    if (instance == NULL) {
        return;
    }

    instance->selected_program =
        (initialProgram < PROGRAM_SELECTOR_COUNT) ? initialProgram : 0U;
}

bool ProgramSelector_Next(ProgramSelector *instance, bool selectionAllowed)
{
    if ((instance == NULL) || !selectionAllowed) {
        return false;
    }

    instance->selected_program++;
    if (instance->selected_program >= PROGRAM_SELECTOR_COUNT) {
        instance->selected_program = 0U;
    }
    return true;
}

uint8_t ProgramSelector_Get(const ProgramSelector *instance)
{
    return (instance != NULL) ? instance->selected_program : 0U;
}
