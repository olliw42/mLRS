//*******************************************************
// Copyright (c) OlliW, OlliW42, www.olliw.eu
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Watchdog standard library
//*******************************************************
// Interface:
//
// #define WDG_TIMEOUT_MS   // use that to set the timeout in ms
// #define WDG_PRESCALER    // alternatively, use these two to set the timeout hardware near
// #define WDG_RELOAD
//
// #define WDG_ENABLED          // set it enable the watchdog
// #define WDG_FORCE_DISABLED   // use that to disable the watchdog
//
//*******************************************************
#ifndef STDSTM32_LL_WDG_H
#define STDSTM32_LL_WDG_H
#ifdef __cplusplus
extern "C" {
#endif


#if !(defined WDG_PRESCALER || defined WDG_RELOAD) && !defined WDG_TIMEOUT_MS
  #define WDG_TIMEOUT_MS  2000 // 2 sec as default
#endif


#if defined STM32G4
  #define IWDG_LSI_FREQ_HZ    32000
#elif defined STM32F1
  #define IWDG_LSI_FREQ_HZ    40000
#elif defined STM32WL
  #define IWDG_LSI_FREQ_HZ    32000
#elif defined STM32H5
  #define IWDG_LSI_FREQ_HZ    32000
#elif defined STM32F3
  #define IWDG_LSI_FREQ_HZ    40000
#elif defined STM32L4
  #define IWDG_LSI_FREQ_HZ    32000
#else
//  #error "STM32 device not supported"
  #warning "Watchdog not supported by STM32 device, disabled"
  #undef WDG_ENABLED
#endif


#if defined WDG_ENABLED && !defined WDG_FORCE_DISABLED

#if !(defined WDG_PRESCALER || defined WDG_RELOAD)
void wdg_calculate_config(uint32_t* prescaler, uint32_t* reload, uint32_t timeout_ms, uint32_t lsi_freq_hz)
{
    static const uint32_t prescalers[] =  {
        LL_IWDG_PRESCALER_4,
        LL_IWDG_PRESCALER_8,
        LL_IWDG_PRESCALER_16,
        LL_IWDG_PRESCALER_32,
        LL_IWDG_PRESCALER_64,
        LL_IWDG_PRESCALER_128,
        LL_IWDG_PRESCALER_256
    };

    *prescaler = LL_IWDG_PRESCALER_32; // 32 kHz: 2.5 sec; 40 kHz: 2 sec
    *reload = 2499;

    if (timeout_ms == 0 || lsi_freq_hz == 0) {
        return;
    }

    if (timeout_ms > 25000) {
        *prescaler = LL_IWDG_PRESCALER_256; // 32 kHz: 32.8 sec; 40 kHz: 26.2 sec
        *reload = 4095;
        return;
    }

    uint32_t divisor = 4;
    for (uint32_t i = 0; i < sizeof(prescalers)/sizeof(prescalers[0]); i++) {
        uint64_t ticks = ((uint64_t)timeout_ms * lsi_freq_hz + divisor * 1000 - 1) / (divisor * 1000);

        if (ticks >= 1 && ticks <= 4096) {
            *prescaler = prescalers[i];
            *reload = ticks - 1;
            return;
        }

        divisor *= 2;
    }
}
#endif


void wdg_refresh(void)
{
    LL_IWDG_ReloadCounter(IWDG);
}


static uint32_t wdg_initialized = 0; // also count how often it is called


void wdg_init(void) 
{
uint32_t prescaler, reload;

    if (wdg_initialized) {
        if (wdg_initialized < UINT32_MAX) wdg_initialized++;
        return;
    }
    wdg_initialized++; // do always, even if init fails

#if defined WDG_PRESCALER || defined WDG_RELOAD
    prescaler = WDG_PRESCALER;
    reload = WDG_RELOAD;
#else
    wdg_calculate_config(&prescaler, &reload, WDG_TIMEOUT_MS, IWDG_LSI_FREQ_HZ);
#endif

    // start LSI explicitly
    //LL_RCC_LSI_Enable();
    //while (LL_RCC_LSI_IsReady() == 0) {}

    // start the watchdog (also starts LSI)
    LL_IWDG_Enable(IWDG);

    // enable write access to configuration registers
    LL_IWDG_EnableWriteAccess(IWDG);

    // configure prescaler and reload value
    LL_IWDG_SetPrescaler(IWDG, prescaler);
    LL_IWDG_SetReloadCounter(IWDG, reload);

    // wait for register updates to complete
    // The timeout prevents an infinite wait, e.g. after a bootloader Go sequence.
    volatile uint32_t timeout = 1000000;
    while (!LL_IWDG_IsReady(IWDG)) { // (LL_IWDG_IsActiveFlag_PVU(IWDG) != 0 || LL_IWDG_IsActiveFlag_RVU(IWDG) != 0)
        if (--timeout == 0) { while(1); } // IWDG is already enabled, so what else can we do ...
    }

    // disable write access
    LL_IWDG_DisableWriteAccess(IWDG);

    // reload counter
    LL_IWDG_ReloadCounter(IWDG);
}

#else

void wdg_init(void) {}
void wdg_refresh(void) {}

#endif // WDG_ENABLED


//-------------------------------------------------------
#ifdef __cplusplus
}
#endif
#endif // STDSTM32_LL_WDG_H
