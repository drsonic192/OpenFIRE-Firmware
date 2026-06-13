 /*!
 * @file OpenFIRElights.h
 * @brief Implementations of RGB lighting for the OpenFIRE project.
 *
 * @copyright That One Seong, 2025
 * @copyright GNU Lesser General Public License
 */ 

#ifndef _OPENFIRELIGHTS_H_
#define _OPENFIRELIGHTS_H_

#include <OpenFIREBoard.h>

#include "OpenFIREDefines.h"
#include "OpenFIREcolors.h"

#ifdef DOTSTAR_ENABLE
    #define LED_ENABLE
    #include <Adafruit_DotStar.h>
#endif // DOTSTAR_ENABLE
#ifdef NEOPIXEL_PIN
    #define LED_ENABLE
#endif
#ifdef LED_ENABLE
    #include <Adafruit_NeoPixel.h>
#endif // LED_ENABLE
/* TODO: Arduino Nano LED support disabled due to instability.
#ifdef ARDUINO_NANO_RP2040_CONNECT
    #define LED_ENABLE
    // Apparently an LED is included, but has to be communicated with through the WiFi chip (or else it throws compiler errors)
    // That said, LEDs are attached to Pins 25(G), 26(B), 27(R).
    #include <WiFiNINA.h>
#endif // ARDUINO_NANO */

// === xShooterGun DIY: LED灯组部件类型 BEGIN ===
// 放在 OF_RGB 类外：嵌套类的默认成员初始化器在外层类定义结束前不可用，
// 会导致 static inline 数组成员无法聚合初始化（GCC 严格执行该规则）。
#ifdef XSHOOTERGUN_LED_GROUPS
enum LedGroupEffect : uint8_t {
    LedGroup_None = 0,
    LedGroup_Static,
    LedGroup_Progress,
    LedGroup_Flash,
    LedGroup_Breathe
};

struct LedGroupDef {
    uint16_t start = 0;
    uint16_t end = 0;
    bool defined = false;
    LedGroupEffect effect = LedGroup_None;
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
    uint16_t param = 0;
    unsigned long effectStartMs = 0;
    bool active = false;
    // xShooterGun: 闪烁次数支持（亮→灭算一次）。flashCount=需要的次数，flashDone=已完成次数。
    uint8_t flashCount = 1;
    uint8_t flashDone = 0;
    bool flashOnPhase = false;
};
#endif // XSHOOTERGUN_LED_GROUPS
// === xShooterGun DIY: LED灯组部件类型 END ===

class OF_RGB
{
public:
    // initializes system and 4pin RGB LEDs.
    // ONLY to be used from setup()
    static void LedInit();

    #ifdef CUSTOM_NEOPIXEL
    static void InitExternPixel(const int &);
    #endif // CUSTOM_NEOPIXEL

    static void SetLedPackedColor(const uint32_t &);

    static void LedOff();

    static void LedUpdate(const uint8_t &, const uint8_t &, const uint8_t &);

    static void SetLedColorFromMode();

    static uint8_t Invert(const uint8_t &orig) { return ~orig; }

    #ifdef CUSTOM_NEOPIXEL
    static inline Adafruit_NeoPixel* externPixel = nullptr;
    #endif // CUSTOM_NEOPIXEL

    // === xShooterGun DIY: LED灯组部件 BEGIN ===
    #ifdef XSHOOTERGUN_LED_GROUPS
    static constexpr uint8_t LED_GROUP_MAX = 10;

    static void ClearLedGroups();
    static void DefineLedGroup(const uint8_t &index, const uint16_t &start, const uint16_t &end);
    // show 形参：true 时本调用立即刷新灯带；false 时仅更新缓冲，由批量命令(LM)末尾统一 ShowGroups()。
    static void SetLedGroupStatic(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const bool &show = true);
    static void SetLedGroupProgress(const uint8_t &index, const uint8_t &percent, const uint8_t &r, const uint8_t &g, const uint8_t &b, const bool &show = true);
    static void SetLedGroupFlash(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const uint16_t &durationMs, const uint8_t &times = 1, const bool &show = true);
    static void SetLedGroupBreathe(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const uint8_t &speed);
    static void SetLedGroupOff(const uint8_t &index, const bool &show = true);
    // 仅刷新灯带一次（供 LM 批量命令在解析完所有段后统一调用）。
    static void ShowGroups();
    static void UpdateLedGroups();
    static void ApplyColorToGroupRange(const uint8_t &index, const uint8_t &r, const uint8_t &g, const uint8_t &b, const uint8_t &fillPercent = 100);

    static inline LedGroupDef ledGroups[LED_GROUP_MAX];
    static inline bool ledGroupsEnabled = false;
    #endif // XSHOOTERGUN_LED_GROUPS
    // === xShooterGun DIY: LED灯组部件 END ===

    // colour when no IR points are seen
    static inline uint32_t IRSeen0Color = WikiColor::Amber;

    // colour when calibrating
    static inline uint32_t CalModeColor = WikiColor::Red;

private:
    // internal addressable LEDs inits
    #ifdef DOTSTAR_ENABLE
    // note if the colours don't match then change the colour format from BGR
    // apparently different lots of DotStars may have different colour ordering ¯\_(ツ)_/¯
    static inline Adafruit_DotStar dotstar = Adafruit_DotStar(1, DOTSTAR_DATAPIN, DOTSTAR_CLOCKPIN, DOTSTAR_BGR);
    #endif // DOTSTAR_ENABLE

    #ifdef NEOPIXEL_PIN
    static inline Adafruit_NeoPixel neopixel = Adafruit_NeoPixel(1, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
    #endif // CUSTOM_NEOPIXEL
};

#endif // _OPENFIRELIGHTS_H_