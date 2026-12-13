/*
 *  Emu80 v. 4.x
 *  © Viktor Pykhonin <pyk@mail.ru> and contributors, 2019-2026
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef VECTOR_H
#define VECTOR_H

#include <vector>
#include "PlatformCore.h"
#include "Ppi8255Circuit.h"
#include "CrtRenderer.h"
#include "FileLoader.h"
#include "Keyboard.h"
#include "KbdLayout.h"
#include "CpuWaits.h"
#include "MouseDevice.h"
#include "SoundMixer.h"

class Ram;
class Rom;
class Fdc1793;
class GeneralSoundSource;
class Cpu8080Compatible;
class Covox;
class AtaDrive;


class VectorRenderer : public CrtRenderer, public IActive
{
    public:
        VectorRenderer();
        ~VectorRenderer();

        void renderFrame() override;

        // derived from EmuObject
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;
        std::string getPropertyStringValue(const std::string& propertyName) override;
        std::string getDebugInfo() override;

        // derived from CrtRenderer
        void toggleCropping() override;

        // палитра, как её писала программа: 16 байт порта 0Ch
        const uint8_t* rawPalette() {return m_rawPalette;}
        uint8_t lineOffset() {return m_lineOffset;}   // прокрутка (порт 03h)
        void toggleColorMode() override;
        void prepareDebugScreen() override;

        // derived from ActiveDevice
        void operate() override;

        void attachMemory(Ram* memory);

        void setBorderColor(uint8_t color);
        void set512pxMode(bool mode512);
        bool mode512() {return m_mode512px;}     // режим 512 сейчас (для снимка VGA ComboLite)
        void setLineOffset(uint8_t lineOffset);
        void setPaletteColor(uint8_t color);
        void setHScroll(uint8_t hs);             // порт 3Bh (ComboLite rev5): прокрутка VGA, снимается на строке 40 растра
        int hscrollLatched() {return m_latchedHScroll;}
        // кадр VGA 512x256 (индексы idx, как VectorVgaDbuf::render512) в цвета с палитрой по лучу: записи порта 0Ch
        // за последний кадр растра проигрываются по строкам и точкам; raw (можно nullptr) -- байты BBGGGRRR точек
        void colorizeVga(const uint8_t* idx, uint32_t* col, uint8_t* raw);
        void vidMemWriteNotify();
        bool frameToScreen(int fx, int fy, int& x512, int& row);   // точка кадра -> точка 0..511 и строка 0..255 сверху

        static EmuObject* create(const EmuValuesList&) {return new VectorRenderer();}

    private:
        const uint8_t c_bwMap[256] = {
            0, 13, 20, 34, 42, 56, 63, 76, 20, 34, 41, 54, 63, 76, 83, 97,
            42, 56, 63, 76, 85, 98, 105, 118, 63, 76, 83, 97, 105, 118, 126, 139,
            82, 96, 103, 116, 125, 138, 145, 158, 103, 116, 123, 137, 145, 158, 166, 179,
            125, 138, 145, 158, 167, 180, 187, 201, 145, 158, 166, 179, 187, 201, 208, 221,
            13, 27, 34, 47, 56, 69, 76, 89, 34, 47, 54, 68, 76, 89, 97, 110,
            56, 69, 76, 89, 98, 111, 118, 132, 76, 89, 97, 110, 118, 132, 139, 152,
            96, 109, 116, 129, 138, 151, 158, 172, 116, 129, 137, 150, 158, 172, 179, 192,
            138, 151, 158, 172, 180, 194, 201, 214, 158, 172, 179, 192, 201, 214, 221, 235,
            20, 34, 41, 54, 63, 76, 83, 97, 41, 54, 61, 75, 83, 97, 104, 117,
            63, 76, 83, 97, 105, 118, 126, 139, 83, 97, 104, 117, 126, 139, 146, 159,
            103, 116, 123, 137, 145, 158, 166, 179, 123, 137, 144, 157, 166, 179, 186, 199,
            145, 158, 166, 179, 187, 201, 208, 221, 166, 179, 186, 199, 208, 221, 228, 242,
            34, 47, 54, 68, 76, 89, 97, 110, 54, 68, 75, 88, 97, 110, 117, 130,
            76, 89, 97, 110, 118, 132, 139, 152, 97, 110, 117, 130, 139, 152, 159, 173,
            116, 129, 137, 150, 158, 172, 179, 192, 137, 150, 157, 170, 179, 192, 199, 213,
            158, 172, 179, 192, 201, 214, 221, 235, 179, 192, 199, 213, 221, 235, 242, 255
            // .02-version
            /*0, 17, 22, 40, 37, 54, 59, 76, 21, 38, 43, 60, 57, 75, 80, 97,
            40, 58, 63, 80, 77, 94, 100, 117, 61, 78, 84, 101, 98, 115, 120, 138,
            81, 98, 103, 121, 118, 135, 140, 157, 102, 119, 124, 141, 138, 156, 161, 178,
            121, 138, 144, 161, 158, 175, 180, 198, 142, 159, 164, 182, 179, 196, 201, 218,
            16, 33, 38, 56, 53, 70, 75, 92, 37, 54, 59, 76, 73, 91, 96, 113,
            56, 73, 79, 96, 93, 110, 115, 133, 77, 94, 99, 117, 114, 131, 136, 153,
            97, 114, 119, 136, 133, 151, 156, 173, 117, 135, 140, 157, 154, 171, 177, 194,
            137, 154, 160, 177, 174, 191, 196, 214, 158, 175, 180, 198, 195, 212, 217, 234,
            21, 38, 43, 60, 57, 75, 80, 97, 41, 59, 64, 81, 78, 95, 101, 118,
            61, 78, 84, 101, 98, 115, 120, 138, 82, 99, 104, 122, 119, 136, 141, 158,
            102, 119, 124, 141, 138, 156, 161, 178, 122, 140, 145, 162, 159, 176, 182, 199,
            142, 159, 164, 182, 179, 196, 201, 218, 163, 180, 185, 202, 199, 217, 222, 239,
            37, 54, 59, 76, 73, 91, 96, 113, 57, 75, 80, 97, 94, 111, 117, 134,
            77, 94, 99, 117, 114, 131, 136, 153, 98, 115, 120, 137, 134, 152, 157, 174,
            117, 135, 140, 157, 154, 171, 177, 194, 138, 155, 161, 178, 175, 192, 197, 215,
            158, 175, 180, 198, 195, 212, 217, 234, 179, 196, 201, 218, 215, 233, 238, 255*/
        };

        uint32_t* m_frameBuf;
        const uint8_t* m_screenMemory;

        bool m_showBorder = false;
        bool m_colorMode = true;

        uint8_t m_lineOffset = 0xFF;
        uint8_t m_latchedLineOffset = 0xFF;
        bool m_lineOffsetIsLatched = false;
        uint8_t m_borderColor = 0;
        bool m_mode512px = false;
        bool m_mode512pxLatched = false;
        uint32_t m_colorPalette[16];
        uint32_t m_bwPalette[16];
        const uint32_t* m_palette= m_colorPalette;
        int m_lastColor = 0;

        unsigned m_ticksPerPixel;

        uint64_t m_curScanlineClock;

        uint64_t m_curFrameClock;
        int m_curFramePixel;

        uint8_t m_rawPalette[16] = {};  // байты, записанные в порт 0Ch (их спрашивает модем ComboLite)

        // журнал записей палитры за кадр растра (для VGA ComboLite): момент -- число точек растра, показанных к записи
        // (строка * 768 + точка), ячейка -- m_lastColor (в картинке заменяется индексом точки VGA pidx), байт порта 0Ch
        struct PalEv {uint32_t t; uint32_t pidx; uint8_t cell, raw; bool pic;};
        std::vector<PalEv> m_palEv, m_palEvDone;
        uint8_t m_palStart[16] = {}, m_palStartDone[16] = {};
        bool m_palDoneValid = false;
        uint8_t m_hscrollLive = 0, m_latchedHScroll = 0;
        bool m_hscrollLatched = false;
        void palWrap();
        static uint32_t colorOf(uint8_t color);
        uint32_t bwOf(uint8_t color) {uint8_t bw = c_bwMap[color]; return (bw << 16) | (bw << 8) | bw;}

        void setColorMode(bool colorMode);
        void prepareFrame();
        void renderLine(int nLine, int firstPx, int LastPx);
        //void advance();
        void advanceTo(uint64_t clocks);
};


class VectorCore : public PlatformCore
{
    public:
        VectorCore();
        //virtual ~VectorCore();

        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        void draw() override;
        void reset() override;
        void vrtc(bool isActive) override;
        void inte(bool isActive) override;

        void attachCrtRenderer(VectorRenderer* crtRenderer);

        static EmuObject* create(const EmuValuesList&) {return new VectorCore();}
    private:
        VectorRenderer* m_crtRenderer = nullptr;
        bool m_intReq = false;
        bool m_intsEnabled = false;
};


class VectorAddrSpace : public AddressableDevice
{
    public:
        //VectorAddrSpace(std::string romFileName);
        //~VectorAddrSpace() override;

        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;
        std::string getDebugInfo() override;
        void reset() override;

        void writeByte(int addr, uint8_t value) override;
        uint8_t readByte(int addr) override;

        void attachRam(AddressableDevice* mem) {m_mainMemory = mem;}
        void attachRom(Rom* rom) {m_rom = rom;}
        void attachRamDisk(int diskNum, AddressableDevice* ramDisk);
        uint8_t peekForStand(int addr);   // стенд: слепок памяти глазами процессора
        uint8_t peekBank(int addr, int bank);   // стенд: A000-DFFF из конкретного банка КД
        void attachCrtRenderer(VectorRenderer* crtRenderer) {m_crtRenderer = crtRenderer;};
        void enableRom() {m_romEnabled = true;}
        void disableRom() {m_romEnabled = false;}
        // ComboLite: окно подставного загрузчика (fakerom.v): 32 КБ на 0000-7FFF, только чтение, записи идут в ОЗУ
        void setLoaderWindow(const uint8_t* win) {m_win = win;}
        void openLoaderWindow(bool on) {m_winOn = on && m_win;}
        bool loaderWindowOpen() const {return m_winOn;}
        void ramDiskControl(int diskNum, int inRamPagesMask, bool stackEnabled, int inRamPage, int stackPage);
        void eramControl(int eramSegment, int eramPageStartAddr, int eramPageEndAddr);

        static EmuObject* create(const EmuValuesList&) {return new VectorAddrSpace();}

    private:
        AddressableDevice* m_mainMemory = nullptr;
        Rom* m_rom = nullptr;
        AddressableDevice* m_ramDisk = nullptr;
        AddressableDevice* m_ramDisk2 = nullptr;
        Cpu8080Compatible* m_cpu = nullptr;
        VectorRenderer* m_crtRenderer = nullptr;

        bool m_romEnabled = true;
        const uint8_t* m_win = nullptr;
        bool m_winOn = false;

        int m_inRamPagesMask = 0;
        bool m_stackDiskEnabled = false;
        int m_inRamDiskPage = 0;
        int m_stackDiskPage = 0;

        int m_inRamPagesMask2 = 0;
        bool m_stackDiskEnabled2 = false;
        int m_inRamDiskPage2 = 0;
        int m_stackDiskPage2 = 0;

        int m_eramSegment = 0;
        uint16_t m_eramPageStartAddr = 0xA000;
        uint16_t m_eramPageEndAddr = 0xDFFF;
        bool m_eram = false;
};


class VectorFileLoader : public FileLoader
{
public:
    //VectorFileLoader();
    bool loadFile(const std::string& fileName, bool run = false) override;

    static EmuObject* create(const EmuValuesList&) {return new VectorFileLoader();}
};


class VectorKeyboard : public Keyboard
{
    public:
        VectorKeyboard();

        void resetKeys() override;
        void processKey(EmuKey key, bool isPressed) override;

        void setMatrixMask(uint8_t mask) {m_mask = ~mask;}
        uint8_t getMatrixData();
        uint8_t getCtrlKeys() {return ~m_ctrlKeys;}

        static EmuObject* create(const EmuValuesList&) {return new VectorKeyboard();}

    private:

        const EmuKey m_keyMatrix[8][8] = {
            { EK_TAB,  EK_LF,    EK_CR,    EK_BSP,       EK_LEFT,    EK_UP,       EK_RIGHT,  EK_DOWN  },
            { EK_HOME, EK_CLEAR, EK_ESC,   EK_F1,        EK_F2,      EK_F3,       EK_F4,     EK_F5    },
            { EK_0,    EK_1,     EK_2,     EK_3,         EK_4,       EK_5,        EK_6,      EK_7     },
            { EK_8,    EK_9,     EK_COLON, EK_SEMICOLON, EK_COMMA,   EK_MINUS,    EK_PERIOD, EK_SLASH },
            { EK_AT,   EK_A,     EK_B,     EK_C,         EK_D,       EK_E,        EK_F,      EK_G     },
            { EK_H,    EK_I,     EK_J,     EK_K,         EK_L,       EK_M,        EK_N,      EK_O     },
            { EK_P,    EK_Q,     EK_R,     EK_S,         EK_T,       EK_U,        EK_V,      EK_W     },
            { EK_X,    EK_Y,     EK_Z,     EK_LBRACKET,  EK_BKSLASH, EK_RBRACKET, EK_CARET,  EK_SPACE }
        };

        const EmuKey m_ctrlKeyMatrix[8] = {
            EK_NONE, EK_NONE, EK_NONE, EK_NONE, EK_NONE, EK_SHIFT, EK_CTRL, EK_LANG
        };

        uint8_t m_keys[8];
        uint8_t m_ctrlKeys;
        uint8_t m_mask = 0;
};


class VectorPpi8255Circuit : public Ppi8255Circuit
{
    public:
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        // derived from Ppi8255Circuit
        uint8_t getPortB() override; // port 02
        uint8_t getPortC() override; // port 01
        void setPortA(uint8_t value) override; // port 03
        void setPortB(uint8_t value) override; // port 02
        void setPortC(uint8_t value) override; // port 01

        void attachKeyboard(VectorKeyboard* kbd) {m_kbd = kbd;}
        void attachRenderer(VectorRenderer* renderer) {m_renderer = renderer;}

        static EmuObject* create(const EmuValuesList&) {return new VectorPpi8255Circuit();}

    private:
        // Источник звука - вывод на магнитофон
        GeneralSoundSource* m_tapeSoundSource;

        VectorKeyboard* m_kbd = nullptr;
        VectorRenderer* m_renderer = nullptr;
};


class VectorPpi8255Circuit2 : public Ppi8255Circuit
{
    public:
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        // derived from Ppi8255Circuit
        void setPortA(uint8_t value) override; // port 03
        uint8_t getPortA() override {return 0x00;} // dummy USPID joystick
        uint8_t getPortC() override {return 0x0E;} // unset printer busy bit
        void setPortC(uint8_t value) override; // port 03

        void attachCovox(Covox* covox) {m_covox = covox;}

        static EmuObject* create(const EmuValuesList&) {return new VectorPpi8255Circuit2();}

    private:
        // Источник звука - ковокс
        Covox* m_covox;

        uint8_t m_printerData = 0;
        bool m_printerStrobe = true;
};


class VectorColorRegister : public AddressableDevice
{
    public:
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        void attachRenderer(VectorRenderer* renderer) {m_renderer = renderer;}

        void writeByte(int addr, uint8_t value) override;
        //uint8_t readByte(int) override;

        static EmuObject* create(const EmuValuesList&) {return new VectorColorRegister();}

    private:
        VectorRenderer* m_renderer = nullptr;
};


// Контроллер USB-мыши KTSerg на шине ВУ, порт D4h (его же повторяет ComboLite). Запись: разряд 5 «1» —
// выключить и сбросить (координаты 128/128), «0» — включить; разряды 3:0 — номер регистра. Чтение — регистр.
// Регистры (шапка mous_r12.asm): 0 кнопки (7 левая, 6 правая, 5 средняя) и младший разряд X режима 512 — он
// обновляется при чтении регистра 1; 1 X 0..255; 2 Y 0..255, растёт вверх; 3 колесо: шаги с прошлого чтения
// этого регистра, -128..127, от себя — плюс; 4, 5 смещение X, Y между
// чтениями ЭТОГО регистра, -128..127; 6, 7 то же, 0..127 и разряд 7 — направление (1 влево / вниз); 8 кнопки
// (0 левая, 1 правая, 2 средняя); 9, 10 смещение X, Y -127..127; 15 — 6Dh («m»).
// В эмуляторе X и Y — место указателя системы над картинкой, смещения считаются по его движению.
// Connected in the config via a Register on port D4h: Register.output -> "control" (port write),
// Register.query -> "query" (port read: the mouse puts the register value on "data" -> Register.input).
// Properties (see MouseDevice): crtRenderer, relative (default no), scale (default 1),
// activityTimeout (default 0 - the mouse is active while enabled by the program)
class VectorMouse : public MouseDevice
{
    public:
        VectorMouse();

        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;
        void reset() override;
        void initConnections() override;

        bool isMouseActive() override;

        static EmuObject* create(const EmuValuesList&) {return new VectorMouse();}

    protected:
        bool frameToMouse(int fx, int fy, int& x, int& y) override;
        void onMove(int dx, int dy) override;
        void onWheel(int steps) override;
        std::string getMouseInfoExt() override;

    private:
        VectorRenderer* m_renderer = nullptr;
        uint8_t m_reg = 15;
        bool m_enabled = false;
        int m_wheel = 0;        // шаги колеса с прошлого чтения регистра 3
        uint8_t m_xLsb = 0;
        int m_acc[6] = {};      // накопители смещений регистров 4, 5, 6, 7, 9, 10 (X — в точках режима 512)

        EmuOutput* m_dataOutput = nullptr;

        void control(uint8_t value);
        void query(int);
        uint8_t readReg();
        void resetRegs();
};


// The system bus has a 4 T-state cycle, the CPU's turn comes once per cycle: every bus
// access (memory or I/O) waits for the next cycle boundary, internal T-states don't
class VectorContention : public CpuContention
{
public:
    int getMemContention(uint16_t, uint64_t clock) override {return getDelay(clock);}
    int getIoContention(uint16_t, uint64_t clock) override {return getDelay(clock);}
    bool hasInternalContention() override {return false;}
    // Keeps the emulation clock aligned at the start of an instruction: it's set
    // before the opcode fetch, so the fetch delay wouldn't be visible to the devices
    int getEndContention(uint64_t clock) override {return getDelay(clock);}

    static EmuObject* create(const EmuValuesList&) {return new VectorContention();}

private:
    int getDelay(uint64_t clock) {return int(-(clock / m_kDiv) & 3);}
};


class VectorKbdLayout : public RkKbdLayout
{
    public:
        static EmuObject* create(const EmuValuesList&) {return new VectorKbdLayout();}

    protected:
        bool processSpecialKeys(PalKeyCode keyCode, bool pressed) override;
        EmuKey translateKey(PalKeyCode keyCode) override;
};


class VectorRamDiskSelector : public AddressableDevice
{
    public:
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        void attachVectorAddrSpace(VectorAddrSpace* vectorAddrSpace) {m_vectorAddrSpace = vectorAddrSpace;}

        void writeByte(int, uint8_t value) override;
        uint8_t readByte(int)  override {return 0xff;}

        uint8_t lastValue() {return m_lastValue;}    // порт только на запись: что записали последним

        static EmuObject* create(const EmuValuesList&) {return new VectorRamDiskSelector();}

    private:
        VectorAddrSpace* m_vectorAddrSpace = nullptr;
        int m_diskNum = 0;
        uint8_t m_lastValue = 0;
};


// Wi-Fi модем платы ComboLite: UART 16550 на портах 28h-2Dh (doc/MODEM.md в репозитории платы,
// https://github.com/ekundo/v06c-combolite), за ним -- AT-команды, telnet и сырой TCP. Код ESP платы
// -- тот же, копией в src/combolite/ (sync.sh); сеть -- настоящая, сокетами хоста: ATDT хост:порт
// идёт в интернет. Вместо ПЛИС и SPI -- модель канала из vchan_sim.c. ESP опрашивается раз в
// миллисекунду времени «Вектора» и при обращении к порту. Регистр квазидиска (порт 10h) и палитру
// модем отдаёт по запросу DIAG: TERM.COM, IRC.COM и GOPHER.COM возвращают их ОС на выходе.
class VectorPcm;

class VectorModem : public AddressableDevice, public IActive
{
    public:
        VectorModem();

        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        void writeByte(int addr, uint8_t value) override;
        uint8_t readByte(int addr) override;

        void operate() override;

        // Плата rev5 (setuphost.h): сброс машины по просьбе платы и решение «ВВОД -- в подставной загрузчик?»
        void boardReset(int how);
        bool boardVvod(bool power);
        void kvazDump(uint8_t* dst);                // квазидиск 1 -> dst (256 КБ)
        void kvazFill(const uint8_t* src);
        static VectorModem* instance();

        static EmuObject* create(const EmuValuesList&) {return new VectorModem();}

    private:
        VectorRenderer* m_renderer = nullptr;
        VectorRamDiskSelector* m_ramDiskSelector = nullptr;
        VectorAddrSpace* m_addrSpace = nullptr;
        AddressableDevice* m_kvaz = nullptr;        // квазидиск 1 (его целиком заменяет образ настройки)
        SoundSource* m_mixPit = nullptr;
        SoundSource* m_mixPc0 = nullptr;
        SoundSource* m_mixCovox = nullptr;
        SoundSource* m_mixAy = nullptr;             // Psg3910SoundSource
        VectorPcm* m_mixPcm = nullptr;
        std::string m_sdDir, m_settingsFile, m_boot;
        bool m_setupInit = false;
        unsigned m_mixSeen = ~0u;

        void poll();
        void setupInit();
        void applyMix();
};


// Проигрыватель PCM платы ComboLite rev5: почтовый порт 3Ch (протокол -- src/combolite/pcm_play.h),
// звук 44 092 Гц, 8 бит, стерео -- поверх AY. Код ESP -- тот же, что на плате (pcm_play.c и
// декодеры WAV, MP3, MOD, копией через sync.sh), ПЛИС и задача ESP -- модель в pcm_host.c.
// Дорожка N -- N-й по алфавиту файл папки musicDir (на плате -- music на карте); ячейки (длинные
// команды) игра грузит из ОЗУ -- это ram. Без PCM в сборке порт читается как FFh: проигрывателя нет.
// Сброс «Вектора» проигрыватель не трогает: на плате ПЛИС сбрасывается только по питанию.
// ComboLite rev5: двойной буфер VGA (порт 3Fh; VGA-DBUF-BLIT.md, разделы 1-2; doc/DBUF.md ветки rev5-dbuf).
// IN 3Fh: без платы (present = no, по умолчанию; EMU80_VGA_DBUF=1 включает) FFh, иначе 0101 00 b m (m -- режим,
// b -- занято). OUT 3Fh: разряд 0 -- режим, разряды 0+1 -- кадр готов (вход в режим сам объявляет кадр готовым).
// Зеркало платы = основное ОЗУ 8000h-FFFFh (записи в квазидиск туда не попадают). Снимок -- в момент OUT, копия
// 0,11 мс + 16 мкс на строку памяти, менявшуюся с прошлого снимка той же чётности (первый -- весь экран, 4,2 мс),
// показ -- с первого кадра VGA (hz, 60) после копии, до него «занято». Записи в видеопамять при «занято» считаются
// (violBytes). Картинка VGA -- MCP vga_screen: в режиме показанный снимок, без режима -- видеопамять сейчас.
class VectorVgaDbuf : public AddressableDevice, public IActive
{
    public:
        VectorVgaDbuf();
        ~VectorVgaDbuf();
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;
        void writeByte(int addr, uint8_t value) override;
        uint8_t readByte(int addr) override;
        void reset() override;
        void operate() override;                 // проход снимка по строкам (точная модель: что попадает в кадр)

        // 256x256 индексов цвета (разряд 3 -- план 8000h); палитра -- renderer()->rawPalette()
        void render(uint8_t* idx);
        // 512x256 индексов: в режиме 512 «Вектора» чётная точка -- {0,0,C000h,E000h}, нечётная -- {8000h,A000h,0,0}
        // (hdl/vid_play.v), в режиме 256 точка 256 повторена
        void render512(uint8_t* idx);
        bool shownMode512();
        VectorRenderer* renderer() {return m_renderer;}
        std::string stat();
        static VectorVgaDbuf* instance() {return s_inst;}
        bool present() {return m_present && m_ram;}
        void kdWrite(int page, int addr, int pc = -1);   // запись процессора: квазидиск 0..7 ({КД, страница}), 8 -- видеоОЗУ
        std::string blitStat();

        static EmuObject* create(const EmuValuesList&) {return new VectorVgaDbuf();}

    private:
        static VectorVgaDbuf* s_inst;
        AddressableDevice* m_ram = nullptr;
        VectorRenderer* m_renderer = nullptr;
        bool m_present = false;
        int m_hz = 60;
        bool m_exact = false;                    // картинка как у платы: снимок по строкам (иначе -- в момент OUT)
        bool m_mode = false, m_pendReady = false;
        int m_phase = 0;                         // 0 -- нет снимка, 1 -- проход по строкам, 2 -- ждёт перехода VGA
        int m_row = 0, m_q = 1;
        uint64_t m_rowAt = 0, m_switchAt = 0, m_busyFrom = 0, m_busyClocks = 0;
        int m_par = 0;
        uint32_t m_curRows = 0;
        uint8_t m_half[2][0x8000];               // половины платы (по строкам)
        uint8_t m_snap[2][0x8000];               // снимок в момент OUT
        uint8_t m_snapScroll[2] = {0xFF, 0xFF};
        // горизонтальная прокрутка VGA (порт 3Bh, только запись, rev5 -- с блиттером; ред. 3.8): точка экрана x =
        // точка памяти (x + n) mod 256, в 512 -- парами; в снимок -- вместе с вертикальной, у каждого снимка своя
        int m_hscroll = 0;
        uint8_t m_snapHs[2] = {0, 0};
        uint32_t m_out3b = 0;
        bool m_snapFull[2] = {true, true};
        uint32_t m_ready = 0, m_shown = 0, m_readyBusy = 0, m_violBytes = 0, m_violFrames = 0, m_lastRows = 0;
        // блиттер (VGA-DBUF-BLIT.md ред. 3, раздел 3): ядро ESP и модель ESP (combolite/blit_host.h); слой сводится
        // по строкам памяти: (процессор & ~маска) | блиттер. В режиме буфера слой снимается вместе с половиной
        bool m_layerOn = false;                  // разряд 2 последней записи OUT 3Fh (и ESP жива)
        bool m_blitter = false;                  // ESP с блиттером (разряд g): по умолчанию нет; vga.blitter = yes или EMU80_BLIT=1
        AddressableDevice* m_kd[2] = {nullptr, nullptr};   // квазидиски: страницы 0..3 и 4..7
        bool m_lsnapOn[2] = {false, false};
        bool m_snapM512[2] = {false, false};     // режим 512 «Вектора» в момент снимка
        void renderAny(uint8_t* idx, bool w512);
        uint8_t* m_lsnap[2] = {nullptr, nullptr};   // 256 строк x 160 байт
        uint8_t* m_llive = nullptr;
        void* m_blit = nullptr;                  // BlitHost
        void setupBlit();
        void resched();

        bool busy() {return m_phase != 0 || m_pendReady;}
        void update();
        void start(uint64_t t);
        void ready();
        bool copyRow(int y);
};


class VectorPcmSoundSource;

class VectorPcm : public AddressableDevice, public IActive
{
    public:
        VectorPcm();
        ~VectorPcm();

        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        void writeByte(int addr, uint8_t value) override;
        uint8_t readByte(int addr) override;

        void operate() override;

        AddressableDevice* ram() {return m_ram;}
        void setMixLevels(double l, double r);    // громкость PCM левого и правого на смесителе платы

        static EmuObject* create(const EmuValuesList&) {return new VectorPcm();}

    private:
        AddressableDevice* m_ram = nullptr;
        VectorPcmSoundSource* m_snd = nullptr;
        std::string m_musicDir;
        bool m_started = false;
        uint64_t m_frac = 0;

        void start();
};


class VectorPcmSoundSource : public SoundSource
{
    public:
        int calcValue() override {return 0;}
        StereoSample getSample() override;
        void setValue(int l, int r);
        void setLevels(double l, double r) {m_gainL = l; m_gainR = r;}

    private:
        int m_l = 0, m_r = 0;
        double m_gainL = 1.0, m_gainR = 1.0;
        int64_t m_sumL = 0, m_sumR = 0;
        uint64_t m_initClock = 0, m_prevClock = 0;
        void updateStats();
};


class VectorEramSelector : public AddressableDevice
{
    public:
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        void attachVectorAddrSpace(VectorAddrSpace* vectorAddrSpace) {m_vectorAddrSpace = vectorAddrSpace;}

        void writeByte(int, uint8_t value) override;
        uint8_t readByte(int)  override {return 0xff;}

        static EmuObject* create(const EmuValuesList&) {return new VectorEramSelector();}

    private:
        VectorAddrSpace* m_vectorAddrSpace = nullptr;
};


class VectorFddControlRegister : public AddressableDevice
{
    public:
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        inline void attachFdc1793(Fdc1793* fdc) {m_fdc = fdc;}

        void writeByte(int addr, uint8_t value) override;
        uint8_t readByte(int)  override {return 0xff;}

        static EmuObject* create(const EmuValuesList&) {return new VectorFddControlRegister();}

    private:
        Fdc1793* m_fdc = nullptr;
};


class VectorHddRegisters : public AddressableDevice
{
    public:
        bool setProperty(const std::string& propertyName, const EmuValuesList& values) override;

        void attachAtaDrive(AtaDrive* ataDrive) {m_ataDrive = ataDrive;}

        void writeByte(int addr, uint8_t value) override;
        uint8_t readByte(int) override;

        static EmuObject* create(const EmuValuesList&) {return new VectorHddRegisters();}

    private:
        AtaDrive* m_ataDrive = nullptr;

        uint8_t m_highR = 0;
        uint8_t m_highW = 0;
};


#endif // VECTOR_H
