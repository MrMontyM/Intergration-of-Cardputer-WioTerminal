// Copyright 2020 Kenta IDA
// LICENSE: Boost Software License
#ifndef LCD_BACKLIGHT_HPP__
#define LCD_BACKLIGHT_HPP__
#include <cstdint>

// Wio Terminal SAMD51 LCD backlight PWM controller.
class LCDBackLight {
private:
  std::uint8_t currentBrightness = 100;
  std::uint8_t maxBrightness = 100;
public:
  std::uint8_t getBrightness() const { return currentBrightness; }
  std::uint8_t getMaxBrightness() const { return maxBrightness; }

  void setBrightness(std::uint8_t brightness) {
    currentBrightness = brightness < maxBrightness ? brightness : maxBrightness;
    TC0->COUNT8.CC[0].reg = currentBrightness;
    while (TC0->COUNT8.SYNCBUSY.bit.CC0);
  }

  void setMaxBrightness(std::uint8_t value) {
    maxBrightness = value;
    if (currentBrightness > maxBrightness) currentBrightness = maxBrightness;
    TC0->COUNT8.PER.reg = maxBrightness;
    while (TC0->COUNT8.SYNCBUSY.bit.PER);
    TC0->COUNT8.CC[0].reg = currentBrightness;
    while (TC0->COUNT8.SYNCBUSY.bit.CC0);
  }

  void initialize() {
    GCLK->PCHCTRL[9].reg = 0 | (1u << 6);
    while (!GCLK->PCHCTRL[9].bit.CHEN);
    GCLK->PCHCTRL[11].reg = 0 | (1u << 6);
    while (!GCLK->PCHCTRL[11].bit.CHEN);
    GCLK->PCHCTRL[33].reg = 0 | (1u << 6);
    while (!GCLK->PCHCTRL[33].bit.CHEN);

    MCLK->APBAMASK.bit.TC0_ = 1;
    MCLK->APBBMASK.bit.EVSYS_ = 1;
    MCLK->APBCMASK.bit.CCL_ = 1;

    PORT->Group[2].DIRSET.reg = (1 << 5);
    PORT->Group[2].EVCTRL.reg = 0x85;

    EVSYS->USER[1].reg = 0x01;
    EVSYS->Channel[0].CHANNEL.reg = 0x74 | (0x02 << 8) | (0x00 << 10);

    CCL->CTRL.reg = (1 << 0);
    CCL->SEQCTRL[0].reg = 0x0;
    CCL->LUTCTRL[0].reg = (0xaau << 24) | (1u << 22) | (0x6 << 8) | (1 << 1);
    CCL->CTRL.reg = (1 << 1);

    TC0->COUNT8.CTRLA.reg = (1u << 0);
    while (TC0->COUNT8.SYNCBUSY.bit.SWRST);
    TC0->COUNT8.CTRLA.reg = (0x01 << 2) | (0x01 << 4) | (0x04 << 8);
    TC0->COUNT8.WAVE.reg = 0x02;
    TC0->COUNT8.CTRLBSET.reg = (1u << 1);
    TC0->COUNT8.PER.reg = maxBrightness;
    TC0->COUNT8.CC[0].reg = currentBrightness;
    TC0->COUNT8.CC[1].reg = 0u;
    TC0->COUNT8.DBGCTRL.bit.DBGRUN = 1;
    TC0->COUNT8.INTFLAG.reg = 0x33;
    while (TC0->COUNT8.SYNCBUSY.reg);
    TC0->COUNT8.CTRLA.bit.ENABLE = 1;
    while (TC0->COUNT8.SYNCBUSY.bit.ENABLE);
  }
};
#endif // LCD_BACKLIGHT_HPP__
