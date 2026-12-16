//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
#ifndef LINUX_MAIN_H
#define LINUX_MAIN_H
#pragma once


void main_loop(void);

int main(int argc, char** argv)
{
    linux_config_init(argc, argv);
    for (;;) main_loop();
    return 0;
}


#endif // LINUX_MAIN_H
