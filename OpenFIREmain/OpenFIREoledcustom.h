/*!
 * @file OpenFIREoledcustom.h
 * @brief xShooterGun DIY: 自定义 OLED 布局渲染（架构 D：通用图元引擎）
 *
 * @copyright xShooterGun project extension
 * @copyright GNU Lesser General Public License
 */

#ifndef _OPENFIREOLEDCUSTOM_H_
#define _OPENFIREOLEDCUSTOM_H_

#include <stdint.h>
#include "OpenFIREDefines.h"

#ifdef XSHOOTERGUN_OLED_CUSTOM

class Adafruit_SSD1306;

namespace OledCustom {

    static constexpr uint8_t OLED_ELEM_MAX = 10;
    static constexpr uint16_t OLED_BITMAP_MAX = 512;
    static constexpr uint8_t OLED_ANIM_MAX_FRAMES = 8;

    enum ElementType : uint8_t {
        Elem_Bitmap = 0,
        Elem_Digits = 1,
        Elem_Progress = 2,
        Elem_RepeatIcons = 3,
        Elem_Animation = 4,
        Elem_Text = 5,
        Elem_BitmapDigits = 6,
        Elem_None = 255
    };

    enum DataSlot : uint8_t {
        Slot_None = 0,
        Slot_Ammo = 1,
        Slot_Life = 2,
        Slot_Damaged = 3,
        Slot_OffScreen = 4
    };

    struct Element {
        bool defined = false;
        ElementType type = Elem_None;
        uint8_t x = 0;
        uint8_t y = 0;
        uint8_t w = 0;
        uint8_t h = 0;
        DataSlot slot = Slot_None;
        uint16_t param = 0;       // max value / fps / frame count
        uint16_t value = 0;       // current value
        bool animPlaying = false;
        uint8_t animFrame = 0;
        unsigned long animLastMs = 0;
        uint16_t bitmapLen = 0;
        uint8_t bitmap[OLED_BITMAP_MAX] = {};
    };

    void Init();
    void ClearAll();
    bool DefineElement(uint8_t idx, uint8_t type, uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t slot, uint16_t param);
    bool UploadBitmap(uint8_t idx, uint16_t len, const uint8_t *data);
    void SetValue(uint8_t idx, uint16_t value);
    void TriggerAnim(uint8_t idx, bool on);
    void MarkDirty();
    void ProcessOffScreen(bool offScreen);
    void RenderIfDue(Adafruit_SSD1306 *display);
    void RenderAll(Adafruit_SSD1306 *display);

    extern Element elements[OLED_ELEM_MAX];
    extern bool customEnabled;
    extern bool dirty;
}

#endif // XSHOOTERGUN_OLED_CUSTOM

#endif // _OPENFIREOLEDCUSTOM_H_
