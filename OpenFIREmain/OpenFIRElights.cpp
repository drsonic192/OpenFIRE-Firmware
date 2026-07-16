 /*!
 * @file OpenFIRElights.cpp
 * @brief Implementations of RGB lighting for the OpenFIRE project.
 *
 * @copyright That One Seong, 2025
 * @copyright GNU Lesser General Public License
 */ 

#include <Arduino.h>
#include <math.h>

#include "OpenFIRElights.h"
#include "OpenFIREprefs.h"
#include "OpenFIREcommon.h"
#include "boards/OpenFIREshared.h"

#ifdef LED_ENABLE
void OF_RGB::LedInit()
{
    #ifdef ARDUINO_RASPBERRY_PI_PICO
        // this only needs to be set for rpipico, as Pico W's LED is tied to the WiFi chip,
        // and thus doesn't take pin direction statements.
        pinMode(PIN_LED, OUTPUT);
    #endif // ARDUINO_RASPBERRY_PI_PICO

    // init DotStar and/or NeoPixel to red during setup()
    // For the onboard NEOPIXEL, if any; it needs to be enabled.
    #ifdef NEOPIXEL_ENABLEPIN
        pinMode(NEOPIXEL_ENABLEPIN, OUTPUT);
        digitalWrite(NEOPIXEL_ENABLEPIN, HIGH);
    #endif // NEOPIXEL_ENABLEPIN
 
    #ifdef DOTSTAR_ENABLE
        dotstar.begin();
    #endif // DOTSTAR_ENABLE

    #ifdef NEOPIXEL_PIN
        neopixel.begin();
    #endif // NEOPIXEL_PIN
 
    /* Arduino Nano LED support disabled due to instability.
    #ifdef ARDUINO_NANO_RP2040_CONNECT
    pinMode(LEDR, OUTPUT);
    pinMode(LEDG, OUTPUT);
    pinMode(LEDB, OUTPUT);
    #endif // NANO_RP2040 */
    LedUpdate(255, 0, 0);
}

#ifdef CUSTOM_NEOPIXEL
void OF_RGB::InitExternPixel(const int &pin)
{
    externPixel = new Adafruit_NeoPixel(OF_Prefs::settings[OF_Const::customLEDcount], pin, NEO_GRB + NEO_KHZ800);
    externPixel->begin();
    // === xShooterGun DIY: 上电即把整条外接灯带写为关闭 BEGIN ===
    // 原逻辑仅当存在静态前缀像素(customLEDstatic>0)时才 show()；当 customLEDstatic==0 时
    // begin() 后从不 show()，WS2812/WS2815 保持上电随机色，直到上位机连接发出首条灯组命令才正常。
    // 此处无条件清零并刷新一次，确保上电即为确定的「关闭」状态(随后再走下方静态前缀逻辑)。
    externPixel->clear();
    externPixel->show();
    // === xShooterGun DIY: 上电即把整条外接灯带写为关闭 END ===
    if(OF_Prefs::settings[OF_Const::customLEDstatic] > 0 &&
       OF_Prefs::settings[OF_Const::customLEDstatic] <= OF_Prefs::settings[OF_Const::customLEDcount]) {
        for(uint i = 0; i < OF_Prefs::settings[OF_Const::customLEDstatic]; ++i) {
            uint32_t color;
            switch(i) {
              case 0:
                color = OF_Prefs::settings[OF_Const::customLEDcolor1];
                break;
              case 1:
                color = OF_Prefs::settings[OF_Const::customLEDcolor2];
                break;
              case 2:
                color = OF_Prefs::settings[OF_Const::customLEDcolor3];
                break;
            }

            if(OF_Prefs::toggles[OF_Const::invertStaticPixels])
                 externPixel->setPixelColor(OF_Prefs::settings[OF_Const::customLEDcount]-1 - i, color);
            else externPixel->setPixelColor(i, color);
        }
        externPixel->show();
    }
}
#endif // CUSTOM_NEOPIXEL

// 32-bit packed color value update across all LED units
void OF_RGB::SetLedPackedColor(const uint32_t &color)
{
#ifdef DOTSTAR_ENABLE
    dotstar.setPixelColor(0, color);
    dotstar.show();
#endif // DOTSTAR_ENABLE
#ifdef NEOPIXEL_PIN
    neopixel.setPixelColor(0, color);
    neopixel.show();
#endif // NEOPIXEL_PIN

#ifdef CUSTOM_NEOPIXEL
    if(externPixel != nullptr) {
        if(OF_Prefs::settings[OF_Const::customLEDstatic] < OF_Prefs::settings[OF_Const::customLEDcount]) {
            if(OF_Prefs::toggles[OF_Const::invertStaticPixels])
                 externPixel->fill(color, 0, OF_Prefs::settings[OF_Const::customLEDcount] - OF_Prefs::settings[OF_Const::customLEDstatic]);
            else externPixel->fill(color, OF_Prefs::settings[OF_Const::customLEDstatic]);
            externPixel->show();
        }
    }
#endif // CUSTOM_NEOPIXEL

    // separate r/g/b values for the following three pin output devices.
    byte r = highByte(color >> 8);
    byte g = highByte(color);
    byte b = lowByte(color);

#ifdef ARDUINO_RASPBERRY_PI_PICO
    // since Pico LED is a simple on/off, round down and average the total color.
    // TODO: Pico W will lock up when addressing its LED (WiFi module problems?)
    if(r < 100 && g < 100 && b < 100)
        digitalWrite(PIN_LED, LOW);
    else digitalWrite(PIN_LED, HIGH);
#endif // ARDUINO_RASPBERRY_PI_PICO/W

#ifdef FOURPIN_LED
    if(FW_Common::ledIsValid) {
        if(OF_Prefs::toggles[OF_Const::commonAnode]) {
            r = ~r;
            g = ~g;
            b = ~b;
        }
        analogWrite(OF_Prefs::pins[OF_Const::ledR], r);
        analogWrite(OF_Prefs::pins[OF_Const::ledG], g);
        analogWrite(OF_Prefs::pins[OF_Const::ledB], b);
    }
#endif // FOURPIN_LED

/* Arduino Nano LED support disabled due to instability.
#ifdef ARDUINO_NANO_RP2040_CONNECT
    // in case the color bytes were already flipped before, as Arduino Nano also uses power sink pins i.e. common anode
    if(FW_Common::ledIsValid && !OF_Prefs::toggles.commonAnode) {
        r = ~r;
        g = ~g;
        b = ~b;
    }
    analogWrite(LEDR, r);
    analogWrite(LEDG, g);
    analogWrite(LEDB, b);
#endif // NANO_RP2040 */
}

void OF_RGB::LedOff()
{
    LedUpdate(0, 0, 0);
}

// Generic R/G/B value update across all LED units
void OF_RGB::LedUpdate(const uint8_t &r, const uint8_t &g, const uint8_t &b)
{
    #ifdef DOTSTAR_ENABLE
        dotstar.setPixelColor(0, r, g, b);
        dotstar.show();
    #endif // DOTSTAR_ENABLE
    #ifdef NEOPIXEL_PIN
        neopixel.setPixelColor(0, r, g, b);
        neopixel.show();
    #endif // NEOPIXEL_PIN

    #ifdef CUSTOM_NEOPIXEL
        if(externPixel != nullptr) {
            if(OF_Prefs::settings[OF_Const::customLEDstatic] < OF_Prefs::settings[OF_Const::customLEDcount]) {
                if(OF_Prefs::toggles[OF_Const::invertStaticPixels])
                     externPixel->fill(Adafruit_NeoPixel::Color(r, g, b), 0, OF_Prefs::settings[OF_Const::customLEDcount] - OF_Prefs::settings[OF_Const::customLEDstatic]);
                else externPixel->fill(Adafruit_NeoPixel::Color(r, g, b), OF_Prefs::settings[OF_Const::customLEDstatic]);
                externPixel->show();
            }
        }
    #endif // CUSTOM_NEOPIXEL

    #ifdef ARDUINO_RASPBERRY_PI_PICO
    // TODO: Pico W will lock up when addressing its LED (WiFi module problems?)
        if(r < 100 && g < 100 && b < 100) digitalWrite(PIN_LED, LOW);
        else digitalWrite(PIN_LED, HIGH);
    #endif // ARDUINO_RASPBERRY_PI_PICO

    #ifdef FOURPIN_LED
        if(FW_Common::ledIsValid) {
            if(OF_Prefs::toggles[OF_Const::commonAnode]) {
                analogWrite(OF_Prefs::pins[OF_Const::ledR], Invert(r));
                analogWrite(OF_Prefs::pins[OF_Const::ledG], Invert(g));
                analogWrite(OF_Prefs::pins[OF_Const::ledB], Invert(b));
            } else {
                analogWrite(OF_Prefs::pins[OF_Const::ledR], r);
                analogWrite(OF_Prefs::pins[OF_Const::ledG], g);
                analogWrite(OF_Prefs::pins[OF_Const::ledB], b);
            }
        }
    #endif // FOURPIN_LED

    /* Arduino Nano LED support disabled due to instability.
    #ifdef ARDUINO_NANO_RP2040_CONNECT
        #ifdef FOURPIN_LED
        // Nano's builtin is a common anode, so we use that logic by default if it's enabled on the external 4-pin;
        // otherwise, invert the values.
        if((FW_Common::ledIsValid && !OF_Prefs::toggles.commonAnode) || !FW_Common::ledIsValid) {
            r = ~r;
            g = ~g;
            b = ~b;
        }
        #else
            r = ~r;
            g = ~g;
            b = ~b;
        #endif // FOURPIN_LED
        analogWrite(LEDR, r);
        analogWrite(LEDG, g);
        analogWrite(LEDB, b);
    #endif // NANO_RP2040 */
}

// === xShooterGun DIY: LED灯组部件 BEGIN ===
#ifdef XSHOOTERGUN_LED_GROUPS

void OF_RGB::ApplyColorToGroupRange(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const uint8_t &fillPercent)
{
    if(index >= LED_GROUP_MAX || !ledGroups[index].defined || externPixel == nullptr)
        return;

    LedGroupDef &group = ledGroups[index];
    uint16_t count = group.end >= group.start ? (group.end - group.start + 1) : 0;
    if(!count) return;

    uint16_t lit = (uint16_t)((uint32_t)count * fillPercent / 100);
    if(fillPercent > 0 && lit == 0) lit = 1;
    uint32_t color = Adafruit_NeoPixel::Color(r, g, b);

    for(uint16_t i = 0; i < count; ++i) {
        uint16_t pixel = group.start + i;
        if(pixel >= OF_Prefs::settings[OF_Const::customLEDcount]) break;
        if(i < lit) externPixel->setPixelColor(pixel, color);
        else externPixel->setPixelColor(pixel, 0);
    }
}

void OF_RGB::ClearLedGroups()
{
    for(uint8_t i = 0; i < LED_GROUP_MAX; ++i)
        ledGroups[i] = LedGroupDef{};
    ledGroupsEnabled = false;
}

void OF_RGB::DefineLedGroup(const uint8_t &index, const uint16_t &start, const uint16_t &end)
{
    if(index >= LED_GROUP_MAX) return;
    ledGroups[index].start = start;
    ledGroups[index].end = end;
    ledGroups[index].defined = true;
    ledGroups[index].effect = LedGroup_None;
    ledGroups[index].active = false;
    ledGroupsEnabled = true;
}

void OF_RGB::SetLedGroupStatic(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const bool &show)
{
    if(index >= LED_GROUP_MAX || !ledGroups[index].defined) return;
    ledGroups[index].effect = LedGroup_Static;
    ledGroups[index].r = r;
    ledGroups[index].g = g;
    ledGroups[index].b = b;
    ledGroups[index].active = true;
    ApplyColorToGroupRange(index, r, g, b, 100);
    if(show) ShowGroups();
}

void OF_RGB::SetLedGroupProgress(const uint8_t &index, const uint8_t &percent, const uint8_t &r, const uint8_t &g, const uint8_t &b, const bool &show)
{
    if(index >= LED_GROUP_MAX || !ledGroups[index].defined) return;
    uint8_t pct = percent > 100 ? 100 : percent;
    ledGroups[index].effect = LedGroup_Progress;
    ledGroups[index].r = r;
    ledGroups[index].g = g;
    ledGroups[index].b = b;
    ledGroups[index].param = pct;
    ledGroups[index].active = true;
    ApplyColorToGroupRange(index, r, g, b, pct);
    if(show) ShowGroups();
}

void OF_RGB::SetLedGroupFlash(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const uint16_t &durationMs, const uint8_t &times, const bool &show)
{
    if(index >= LED_GROUP_MAX || !ledGroups[index].defined) return;
    ledGroups[index].effect = LedGroup_Flash;
    ledGroups[index].r = r;
    ledGroups[index].g = g;
    ledGroups[index].b = b;
    ledGroups[index].param = durationMs ? durationMs : 200;
    ledGroups[index].effectStartMs = millis();
    ledGroups[index].active = true;
    ledGroups[index].flashCount = times ? times : 1;
    ledGroups[index].flashDone = 0;
    ledGroups[index].flashOnPhase = true;
    ApplyColorToGroupRange(index, r, g, b, 100);
    if(show) ShowGroups();
}

void OF_RGB::SetLedGroupBreathe(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const uint8_t &speed)
{
    if(index >= LED_GROUP_MAX || !ledGroups[index].defined) return;
    ledGroups[index].effect = LedGroup_Breathe;
    ledGroups[index].r = r;
    ledGroups[index].g = g;
    ledGroups[index].b = b;
    ledGroups[index].param = speed ? speed : 3;
    ledGroups[index].effectStartMs = millis();
    ledGroups[index].active = true;
}

void OF_RGB::SetLedGroupOff(const uint8_t &index, const bool &show)
{
    if(index >= LED_GROUP_MAX || !ledGroups[index].defined) return;
    ledGroups[index].effect = LedGroup_None;
    ledGroups[index].active = false;
    ApplyColorToGroupRange(index, 0, 0, 0, 0);
    if(show) ShowGroups();
}

// 供 LM 批量命令在写完所有灯组缓冲后统一刷新灯带一次。
// 所有灯组刷新都收口到此处，便于统一门控（验证开关 XSHOOTERGUN_LED_GROUP_SHOW_OFF）。
void OF_RGB::ShowGroups()
{
    if(externPixel == nullptr) return;
#ifndef XSHOOTERGUN_LED_GROUP_SHOW_OFF
    externPixel->show();
#endif
}

void OF_RGB::UpdateLedGroups()
{
    if(!ledGroupsEnabled || externPixel == nullptr) return;

    bool changed = false;
    unsigned long now = millis();

    for(uint8_t i = 0; i < LED_GROUP_MAX; ++i) {
        if(!ledGroups[i].defined || !ledGroups[i].active) continue;

        switch(ledGroups[i].effect) {
            case LedGroup_Flash:
                if(now - ledGroups[i].effectStartMs >= ledGroups[i].param) {
                    ledGroups[i].effectStartMs = now;
                    if(ledGroups[i].flashOnPhase) {
                        // 当前为「亮」半周期结束 → 熄灭，并计一次完成
                        ledGroups[i].flashOnPhase = false;
                        ApplyColorToGroupRange(i, 0, 0, 0, 0);
                        changed = true;
                        ledGroups[i].flashDone++;
                        if(ledGroups[i].flashDone >= ledGroups[i].flashCount) {
                            ledGroups[i].active = false;
                            ledGroups[i].effect = LedGroup_None;
                        }
                    } else {
                        // 「灭」半周期结束 → 再次点亮，进入下一次闪烁
                        ledGroups[i].flashOnPhase = true;
                        ApplyColorToGroupRange(i, ledGroups[i].r, ledGroups[i].g, ledGroups[i].b, 100);
                        changed = true;
                    }
                }
                break;
            case LedGroup_Breathe:
            {
                uint16_t speed = ledGroups[i].param ? ledGroups[i].param : 3;
                float phase = (now / (float)(110 - speed * 10));
                float wave = (sin(phase) + 1.0f) * 0.5f;
                uint8_t br = (uint8_t)(ledGroups[i].r * wave);
                uint8_t bg = (uint8_t)(ledGroups[i].g * wave);
                uint8_t bb = (uint8_t)(ledGroups[i].b * wave);
                ApplyColorToGroupRange(i, br, bg, bb, 100);
                changed = true;
                break;
            }
            default:
                break;
        }
    }

    if(changed) ShowGroups();
}

#endif // XSHOOTERGUN_LED_GROUPS
// === xShooterGun DIY: LED灯组部件 END ===

#endif // LED_ENABLE