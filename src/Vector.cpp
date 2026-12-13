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

#include <sstream>
#include <algorithm>
#include <cstring>

#include "Globals.h"
#include "EmuCalls.h"
#include "Vector.h"
#include "EmuWindow.h"
#include "Cpu.h"
#include "Platform.h"
#include "Emulation.h"
#include "Memory.h"
#include "Fdc1793.h"
#include "SoundMixer.h"
#include "WavReader.h"
#include "Covox.h"
#include "PrnWriter.h"
#include "AtaDrive.h"
#include "EmuAuto.h"
#include "Psg3910.h"
#include "Pal.h"
#ifdef VECTOR_MODEM
#include "combolite/setuphost.h"
#endif

using namespace std;

// Стенд: слепок памяти ТАК, КАК ЕЁ ВИДИТ ПРОЦЕССОР -- с учётом того, что
// МикроДОС держит страницу квазидиска подключённой над экранным ОЗУ.
static VectorAddrSpace* g_autoAs = nullptr;
int autoPeekMain(uint16_t addr)
{
    return g_autoAs ? g_autoAs->peekForStand(addr) : -1;
}

int autoPeekBank(uint16_t addr, int bank)
{
    return g_autoAs ? g_autoAs->peekBank(addr, bank) : -1;
}


void VectorAddrSpace::reset() {
    m_romEnabled = true;
    m_winOn = false;
#ifdef VECTOR_MODEM
    bh_window_closed();
#endif
    m_inRamPagesMask = 0;
    m_stackDiskEnabled = false;
    m_inRamDiskPage = 0;
    m_stackDiskPage = 0;
    m_inRamPagesMask2 = 0;
    m_stackDiskEnabled2 = false;
    m_inRamDiskPage2 = 0;
    m_stackDiskPage2 = 0;
    m_eramSegment = 0;
    m_eramPageStartAddr = 0xA000;
    m_eramPageEndAddr = 0xDFFF;
}


void VectorAddrSpace::writeByte(int addr, uint8_t value)
{
    if (m_eram) {
        // ERAM
        if (m_stackDiskEnabled && m_cpu->checkForStackOperation())
            m_ramDisk->writeByte(m_eramSegment * 0x40000 + m_stackDiskPage * 0x10000 + addr, value);
        else if (m_inRamPagesMask & 2 && addr >= m_eramPageStartAddr && addr <= m_eramPageEndAddr)
            m_ramDisk->writeByte(m_eramSegment * 0x40000 + m_inRamDiskPage * 0x10000 + addr, value);
        else {
            if (addr >= 0x8000 && m_crtRenderer)
                m_crtRenderer->vidMemWriteNotify();
            m_mainMemory->writeByte(addr, value);
        }
        return;
    }

    // Barkar
    // блиттер ComboLite: записи процессора в квазидиск сбрасывают кэш картинок ESP по блокам 32 КБ
    VectorVgaDbuf* vga = VectorVgaDbuf::instance();
    if (m_stackDiskEnabled && m_cpu->checkForStackOperation()) {
        autoWrite2(addr & 0xFFFF, value, 3);
        m_ramDisk->writeByte(m_stackDiskPage * 0x10000 + addr, value);
        if (vga) vga->kdWrite(m_stackDiskPage, addr, m_cpu->getPC());
    } else if (m_stackDiskEnabled2 && m_cpu->checkForStackOperation()) {
        autoWrite2(addr & 0xFFFF, value, 4);
        m_ramDisk2->writeByte(m_stackDiskPage2 * 0x10000 + addr, value);
        if (vga) vga->kdWrite(4 + m_stackDiskPage2, addr, m_cpu->getPC());
    } else if (m_inRamPagesMask && (addr >= 0x8000) && m_inRamPagesMask & (1 << ((addr & 0x6000) >> 13))) {
        autoWrite2(addr & 0xFFFF, value, 1);
        m_ramDisk->writeByte(m_inRamDiskPage * 0x10000 + addr, value);
        if (vga) vga->kdWrite(m_inRamDiskPage, addr, m_cpu->getPC());
    } else if (m_inRamPagesMask2 && (addr >= 0x8000) && m_inRamPagesMask2 & (1 << ((addr & 0x6000) >> 13))) {
        autoWrite2(addr & 0xFFFF, value, 2);
        m_ramDisk2->writeByte(m_inRamDiskPage2 * 0x10000 + addr, value);
        if (vga) vga->kdWrite(4 + m_inRamDiskPage2, addr, m_cpu->getPC());
    } else {
        if (addr >= 0x8000 && m_crtRenderer)
            m_crtRenderer->vidMemWriteNotify();
        if (vga && addr >= 0x8000)
            vga->kdWrite(8, addr, m_cpu->getPC());   // видеоОЗУ (зеркало): сторож кольца
        g_autoAs = this;
        autoWrite2(addr & 0xFFFF, value, 0);   // стенд: запись именно в основное ОЗУ
        m_mainMemory->writeByte(addr, value);
    }
}


uint8_t VectorAddrSpace::peekForStand(int addr)
{
    // как readByte, но без ПЗУ и без учёта стековых операций
    if (m_inRamPagesMask && (addr >= 0x8000) && m_inRamPagesMask & (1 << ((addr & 0x6000) >> 13)))
        return m_ramDisk->readByte(m_inRamDiskPage * 0x10000 + addr);
    if (m_inRamPagesMask2 && (addr >= 0x8000) && m_inRamPagesMask2 & (1 << ((addr & 0x6000) >> 13)))
        return m_ramDisk2->readByte(m_inRamDiskPage2 * 0x10000 + addr);
    return m_mainMemory->readByte(addr);
}


// Слепок конкретного банка КД для окна A000-DFFF (независимо от текущего порта 10h).
// bank 0..3 -> m_ramDisk[bank*0x10000 + addr]; вне окна и без КД -- основное ОЗУ.
uint8_t VectorAddrSpace::peekBank(int addr, int bank)
{
    // bank 0..3 -- банк КД; bank>=4 -- основное ОЗУ (окно выкл, порт 10h=0)
    if (bank < 4 && m_ramDisk && addr >= 0x8000)
        return m_ramDisk->readByte(bank * 0x10000 + addr);
    return m_mainMemory->readByte(addr);
}


uint8_t VectorAddrSpace::readByte(int addr)
{
    if (m_eram) {
        // ERAM
        if (m_stackDiskEnabled && m_cpu->checkForStackOperation())
            return m_ramDisk->readByte(m_eramSegment * 0x40000 + m_stackDiskPage * 0x10000 + addr);
        if (m_inRamPagesMask & 2 && addr >= m_eramPageStartAddr && addr <= m_eramPageEndAddr)
            return m_ramDisk->readByte(m_eramSegment * 0x40000 + m_inRamDiskPage * 0x10000 + addr);
        if (m_winOn && addr < 0x8000)
            return m_win[addr];
        if (m_romEnabled && addr < m_rom->getSize())
            return m_rom->readByte(addr); // add rom check
        else
            return m_mainMemory->readByte(addr);
    }

    // Barkar
    if (m_stackDiskEnabled && m_cpu->checkForStackOperation())
        return m_ramDisk->readByte(m_stackDiskPage * 0x10000 + addr);
    if (m_stackDiskEnabled2 && m_cpu->checkForStackOperation())
        return m_ramDisk2->readByte(m_stackDiskPage2 * 0x10000 + addr);
    if (m_inRamPagesMask && (addr >= 0x8000) && m_inRamPagesMask & (1 << ((addr & 0x6000) >> 13)))
        return m_ramDisk->readByte(m_inRamDiskPage * 0x10000 + addr);
    if (m_inRamPagesMask2 && (addr >= 0x8000) && m_inRamPagesMask2 & (1 << ((addr & 0x6000) >> 13)))
        return m_ramDisk2->readByte(m_inRamDiskPage2 * 0x10000 + addr);
    if (m_winOn && addr < 0x8000)
        return m_win[addr];
    if (m_romEnabled && addr < m_rom->getSize())
        return m_rom->readByte(addr); // add rom check
    else
        return m_mainMemory->readByte(addr);
}


void VectorAddrSpace::attachRamDisk(int diskNum, AddressableDevice* ramDisk)
{
    if (diskNum == 0)
        m_ramDisk = ramDisk;
    else // if (diskNum == 1)
        m_ramDisk2 = ramDisk;
}

void VectorAddrSpace::ramDiskControl(int diskNum, int inRamPagesMask, bool stackEnabled, int inRamPage, int stackPage)
{
    if (diskNum == 0) {
        m_inRamPagesMask = inRamPagesMask;
        m_stackDiskEnabled = stackEnabled;
        m_inRamDiskPage = inRamPage;
        m_stackDiskPage = stackPage;
    } else { // if (diskNum == 1)
        m_inRamPagesMask2 = inRamPagesMask;
        m_stackDiskEnabled2 = stackEnabled;
        m_inRamDiskPage2 = inRamPage;
        m_stackDiskPage2 = stackPage;
    }
}


void VectorAddrSpace::eramControl(int eramSegment, int eramPageStartAddr, int eramPageEndAddr)
{
    m_eramSegment = eramSegment;
    m_eramPageStartAddr = eramPageStartAddr;
    m_eramPageEndAddr = eramPageEndAddr;
}


bool VectorAddrSpace::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "ram") {
        attachRam(static_cast<AddressableDevice*>(g_emulation->findObject(values[0].asString())));
        return true;
    } else if (propertyName == "rom") {
        attachRom(static_cast<Rom*>(g_emulation->findObject(values[0].asString())));
        return true;
    } else if (propertyName == "ramDisk") {
        int diskNum = values[1].asInt();
        if (diskNum == 0 || diskNum == 1) {
            attachRamDisk(diskNum, static_cast<AddressableDevice*>(g_emulation->findObject(values[0].asString())));
            return true;
        }
        return false;
    } else  if (propertyName == "cpu") {
        m_cpu = static_cast<Cpu8080Compatible*>(g_emulation->findObject(values[0].asString()));
        return m_cpu;
    } else if (propertyName == "crtRenderer") {
            attachCrtRenderer(static_cast<VectorRenderer*>(g_emulation->findObject(values[0].asString())));
            return true;
    } else if (propertyName == "eram") {
        if (values[0].asString() == "yes" || values[0].asString() == "no") {
            m_eram = values[0].asString() == "yes";
            return true;
        }
    }
    return false;

}


string VectorAddrSpace::getDebugInfo()
{
    stringstream ss;

    if (!m_eram) {
        if (m_stackDiskEnabled || m_inRamPagesMask != 0) {
            ss << "ED1:";
            for (int i = 0; i < 4; i++)
                ss << ((m_inRamPagesMask & (1 << i)) ? "+" : "-");
            ss << "/" << m_inRamDiskPage;
            ss << " S";
            if (m_stackDiskEnabled)
                ss << m_stackDiskPage;
            else
                ss << "-";
            //ss << "\n";
        }

        if (m_stackDiskEnabled2 || m_inRamPagesMask2 != 0) {
            ss << "ED2:";
            for (int i = 0; i < 4; i++)
                ss << ((m_inRamPagesMask2 & (1 << i)) ? "+" : "-");
            ss << "/" << m_inRamDiskPage2;
            ss << " S";
            if (m_stackDiskEnabled2)
                ss << m_stackDiskPage2;
            else
                ss << "-";
            //ss << "\n";
        }
    }

    return ss.str();
}


VectorCore::VectorCore()
{
    // ...
}


void VectorCore::reset()
{
    m_intReq = false;
    m_intsEnabled = false;
}


void VectorCore::draw()
{
    m_window->drawFrame(m_crtRenderer->getPixelData());
    m_window->endDraw();
}


void VectorCore::inte(bool isActive)
{
    m_intsEnabled = isActive;
    if (!isActive)
        m_intReq = false;
    else if (m_intReq) {
        Cpu8080Compatible* cpu = static_cast<Cpu8080Compatible*>(m_platform->getCpu());
        if (cpu->getInte())
            cpu->intRst(7);
    }
}


void VectorCore::vrtc(bool isActive)
{
    if (isActive)
        g_emulation->screenUpdateReq();

    if (isActive && m_intsEnabled) {
        m_intReq = true;
        Cpu8080Compatible* cpu = static_cast<Cpu8080Compatible*>(m_platform->getCpu());
        if (cpu->getInte())
            cpu->intRst(7);
    }
}


void VectorCore::attachCrtRenderer(VectorRenderer* crtRenderer)
{
    m_crtRenderer = crtRenderer;
}


bool VectorCore::setProperty(const string& propertyName, const EmuValuesList& values)
{
    if (PlatformCore::setProperty(propertyName, values))
        return true;

    if (propertyName == "crtRenderer") {
        attachCrtRenderer(static_cast<VectorRenderer*>(g_emulation->findObject(values[0].asString())));
        return true;
    }
    return false;
}


VectorRenderer::VectorRenderer()
{
    const int pixelFreq = 12; // MHz
    const int maxBufSize = 626 * 288; // 626 = 704 / 13.5 * pixelFreq

    m_sizeX = m_prevSizeX = 512;
    m_sizeY = m_prevSizeY = 256;
    m_aspectRatio = m_prevAspectRatio = 5184. / 704 / pixelFreq;
    m_bufSize = m_prevBufSize = m_sizeX * m_sizeY;
    m_pixelData = new uint32_t[maxBufSize];
    m_prevPixelData = new uint32_t[maxBufSize];
    memset(m_pixelData, 0, m_bufSize * sizeof(uint32_t));
    memset(m_prevPixelData, 0, m_prevBufSize * sizeof(uint32_t));

    m_ticksPerPixel = g_emulation->getFrequency() / 12000000;
    m_curScanlineClock = m_curClock;

    m_curFramePixel = 0;
    m_curFrameClock = m_curClock;

    m_frameBuf = new uint32_t[maxBufSize];

    memset(m_colorPalette, 0, sizeof(uint32_t) * 16);
    memset(m_bwPalette, 0, sizeof(uint32_t) * 16);
    m_palette = m_colorPalette;

    prepareFrame(); // prepare 1st frame dimensions
}


VectorRenderer::~VectorRenderer()
{
    delete[] m_frameBuf;
}


void VectorRenderer::operate()
{
    advanceTo(m_curClock);
    m_curFrameClock = m_curClock;
    m_curFramePixel = 0;
    m_curClock += m_ticksPerPixel * 768 * 312;
    m_lineOffsetIsLatched = false;
    m_hscrollLatched = false;
    palWrap();
    renderFrame();
    m_platform->getCore()->vrtc(true);
    m_mode512pxLatched = m_mode512px;
    m_lastColor = 0;
}


void VectorRenderer::advanceTo(uint64_t clock)
{
    const int bias = 189;

    if (clock <= m_curFrameClock)
        return;

    int toPixel = (int64_t(clock) - int64_t(m_curFrameClock)) / m_ticksPerPixel + bias;

    if (toPixel <= m_curFramePixel) {
        if (toPixel < 40 * 768 || toPixel >= 296 * 768)
            m_lastColor = m_borderColor;
        return;
    }

    if (toPixel >= 312 * 768)
        toPixel = 312 * 768 - 1;

    if (!m_lineOffsetIsLatched && toPixel > 768 * 40 + 180) {
        m_lineOffsetIsLatched = true;
        m_latchedLineOffset = m_lineOffset;
    }
    if (!m_hscrollLatched && toPixel > 768 * 40) {   // прокрутка 3Bh VGA: значение на строке 40
        m_hscrollLatched = true;
        m_latchedHScroll = m_hscrollLive;
    }

    int firstLine = m_curFramePixel / 768;
    int firstPixel = m_curFramePixel % 768;
    int lastLine = toPixel / 768;
    int lastPixel = toPixel % 768;
    m_curFramePixel = toPixel;
    renderLine(firstLine, firstPixel, firstLine == lastLine ? lastPixel : 768);
    for (int line = firstLine + 1; line < lastLine; line++)
        renderLine(line, 0, 768);
    if (firstLine != lastLine)
        renderLine(lastLine, 0, lastPixel);
}


void VectorRenderer::setBorderColor(uint8_t color)
{
    advanceTo(m_platform->getCpuClock() + m_ticksPerPixel * 16);
    m_borderColor = color;
}


void VectorRenderer::set512pxMode(bool mode512)
{
    advanceTo(m_platform->getCpuClock() + m_ticksPerPixel * 2);
    m_mode512px = mode512;
}


void VectorRenderer::setLineOffset(uint8_t lineOffset)
{
    advanceTo(m_platform->getCpuClock() + m_ticksPerPixel * 16);
    m_lineOffset = lineOffset;
}


uint32_t VectorRenderer::colorOf(uint8_t color)
{
    return ((color & 0x7) << 21) | ((color & 0x7) << 18) | ((color & 0x6) << 15) |
           ((color & 0x38) << 10) | ((color & 0x38) << 7) | ((color & 0x30) << 4) |
           (color & 0xC0) | ((color & 0xC0) >> 2) | ((color & 0xC0) >> 4) | ((color & 0xC0) >> 6);
}


void VectorRenderer::setPaletteColor(uint8_t color)
{
    advanceTo(m_platform->getCpuClock() - m_ticksPerPixel * 5);

    m_rawPalette[m_lastColor & 15] = color;
    m_colorPalette[m_lastColor] = colorOf(color);
    m_bwPalette[m_lastColor] = bwOf(color);

    // журнал для VGA: запись действует с точки m_curFramePixel, ячейка -- цвет последней показанной точки (m_lastColor)
    if (m_palEv.size() < 32768 && m_curFramePixel > 0) {
        int q = m_curFramePixel - 1, ql = q / 768, qx = q % 768 - 181;
        bool pic = ql >= 40 && ql < 296 && qx >= 0 && qx < 512;
        m_palEv.push_back({(uint32_t)m_curFramePixel, pic ? (uint32_t)((ql - 40) * 512 + qx) : 0u,
                           (uint8_t)(m_lastColor & 15), color, pic});
    }
}


// конец кадра растра: записи кадра и палитра в его начале уходят в «готовый» кадр, который покажет VGA; новый кадр
// начинается с палитры, что стоит сейчас
void VectorRenderer::palWrap()
{
    m_palEvDone.swap(m_palEv);
    m_palEv.clear();
    memcpy(m_palStartDone, m_palStart, 16);
    memcpy(m_palStart, m_rawPalette, 16);
    m_palDoneValid = true;
}


void VectorRenderer::setHScroll(uint8_t hs)
{
    advanceTo(m_platform->getCpuClock() + m_ticksPerPixel * 16);
    m_hscrollLive = hs;
}


void VectorRenderer::colorizeVga(const uint8_t* idx, uint32_t* col, uint8_t* raw)
{
    uint8_t pr[16];
    uint32_t pc[16];
    if (m_palDoneValid)
        memcpy(pr, m_palStartDone, 16);
    else
        memcpy(pr, m_rawPalette, 16);
    auto paint = [&](int i) {pc[i] = m_colorMode ? colorOf(pr[i]) : bwOf(pr[i]);};
    for (int i = 0; i < 16; i++)
        paint(i);
    const std::vector<PalEv>& ev = m_palEvDone;
    size_t k = 0, n = m_palDoneValid ? ev.size() : 0;
    for (int y = 0; y < 256; y++) {
        uint32_t lt = (uint32_t)((40 + y) * 768 + 181);
        for (int x = 0; x < 512; x++) {
            while (k < n && ev[k].t <= lt + x) {
                int cell = (ev[k].pic ? idx[ev[k].pidx] : ev[k].cell) & 15;
                pr[cell] = ev[k].raw;
                paint(cell);
                k++;
            }
            int i = idx[y * 512 + x] & 15;
            col[y * 512 + x] = pc[i];
            if (raw)
                raw[y * 512 + x] = pr[i];
        }
    }
}


bool VectorRenderer::frameToScreen(int fx, int fy, int& x512, int& row)
{
    if (m_showBorder) {
        fx -= 57;   // картинка в рамке: та же область, что вырезает renderFrame без рамки
        fy -= 16;
    }
    if (fx < 0 || fx >= 512 || fy < 0 || fy >= 256)
        return false;
    x512 = fx;
    row = fy;
    return true;
}


void VectorRenderer::vidMemWriteNotify()
{
    advanceTo(m_platform->getCpuClock() + m_ticksPerPixel * 8);
}


void VectorRenderer::renderLine(int nLine, int firstPx, int lastPx)
{
    // Render scan line #nLine
    // Vertical: 0-22 - invisible, 23-39 - border, 40-295 - visible, 296-311 - border) from firstPx to lastPx
    // Horizonlal: 0-123 - invisible, 124-180 - border, 181-692 - active area, 693-749 - border, 750-767 - invisible
    // (lastPx is non-inclusive)

    if (nLine < 24) {
        m_lastColor = m_borderColor;
        return;
    }

    uint32_t* linePtr = m_frameBuf + (nLine - 24) * 626;
    uint32_t* ptr;

    if (nLine < 40 || nLine >= 296) {
        // upper and lower borders
        if (firstPx < 124) firstPx = 124;
        ptr = linePtr + firstPx - 124;
        m_lastColor = m_borderColor;
        for (int px = firstPx; px < lastPx && px < 750; px++) {
            *ptr++ = m_palette[m_mode512px ? (px & 1 ? m_borderColor & 0x0c : m_borderColor & 0x03) : m_borderColor];
        }
    } else {
        // left border
        if (firstPx < 124) firstPx = 124;
        ptr = linePtr + firstPx - 124;
        for (int px = firstPx; px < lastPx && px < 181; px++)
            *ptr++ = m_palette[m_mode512px ? (px & 1 ? m_borderColor & 0x0c : m_borderColor & 0x03) : m_borderColor];

        // active area
        if (firstPx < 181) firstPx = 181;
        ptr = linePtr + firstPx - 124;
        uint8_t rollOff = uint8_t(m_latchedLineOffset - nLine + 40);
        for (int px = firstPx - 181; px < lastPx - 181 && px < 693 - 181; px++) {
            int dot = (px & 0x0E) >> 1;
            int offset = ((px & 0x1F0) << 4) | rollOff;
            uint8_t btY = m_screenMemory[0x8000 + offset] << dot;
            uint8_t btR = m_screenMemory[0xA000 + offset] << dot;
            uint8_t btG = m_screenMemory[0xC000 + offset] << dot;
            uint8_t btB = m_screenMemory[0xE000 + offset] << dot;
            int logBGcolor = ((btG & 0x80) >> 6) | ((btB & 0x80) >> 7);
            int logYRcolor = ((btY & 0x80) >> 4) | ((btR & 0x80) >> 5);
            m_lastColor = logYRcolor | logBGcolor;
            if (m_mode512px) {
                *ptr++ = m_palette[px & 1 ? m_lastColor & 0x0c : m_lastColor & 0x03];
            } else {
                *ptr++ = m_palette[m_lastColor];
            }
        }

        // right border
        if (firstPx < 693) firstPx = 693;
        ptr = linePtr + firstPx - 124;
        for (int px = firstPx; px < lastPx && px < 750; px++)
            *ptr++ = m_palette[m_mode512px ? (px & 1 ? m_borderColor & 0x0c : m_borderColor & 0x03) : m_borderColor];

        if (lastPx < 182 || lastPx >= 694)
            m_lastColor = m_borderColor;
    }
}


void VectorRenderer::renderFrame()
{
    swapBuffers();
    prepareFrame();

    if (m_showBorder)
        memcpy(m_pixelData, m_frameBuf, m_sizeX * m_sizeY * sizeof(uint32_t));
    else {
        uint32_t* ptr = m_frameBuf + 626 * 16 + 57;
        for (int i = 0; i < 256 * 512; i += 512) {
            memcpy(m_pixelData + i, ptr, 512 * sizeof(uint32_t));
            ptr += 626;
        }
    }

    // плата ComboLite rev5 с двойным буфером VGA: основное окно показывает её кадр VGA, 512 точек в строке (режим 512
    // «Вектора» -- по точкам, в режиме 256 точка VGA -- две)
    VectorVgaDbuf* vga = VectorVgaDbuf::instance();
    if (vga && vga->present()) {
        static uint8_t idx[512 * 256];
        static uint32_t col[512 * 256];
        vga->render512(idx);
        colorizeVga(idx, col, nullptr);          // палитра по лучу: мультиколор виден и на VGA
        uint32_t* dst = m_pixelData + (m_showBorder ? 626 * 16 + 57 : 0);
        int stride = m_showBorder ? 626 : 512;
        for (int y = 0; y < 256; y++, dst += stride)
            memcpy(dst, col + y * 512, 512 * sizeof(uint32_t));
    }
}


void VectorRenderer::prepareFrame()
{
    if (!m_showBorder) {
        m_sizeX = 512;
        m_sizeY = 256;
        m_aspectRatio = 576.0 * 9 / 704 / 12;
    } else {
        m_sizeX = 626;
        m_sizeY = 288;
        m_aspectRatio = double(m_sizeY) * 4 / 3 / m_sizeX;
    }
}


void VectorRenderer::prepareDebugScreen()
{
    advanceTo(g_emulation->getCurClock());
    enableSwapBuffersOnce();
    renderFrame();
}


void VectorRenderer::setColorMode(bool colorMode)
{
    m_colorMode = colorMode;
    m_palette = m_colorMode ? m_colorPalette : m_bwPalette;
}


void VectorRenderer::toggleColorMode()
{
    setColorMode(!m_colorMode);
}


void VectorRenderer::toggleCropping()
{
    m_showBorder = !m_showBorder;
}


void VectorRenderer::attachMemory(Ram* memory)
{
    m_screenMemory = memory->getDataPtr();
}


bool VectorRenderer::setProperty(const string& propertyName, const EmuValuesList& values)
{
    if (CrtRenderer::setProperty(propertyName, values))
        return true;

    if (propertyName == "memory") {
        attachMemory(static_cast<Ram*>(g_emulation->findObject(values[0].asString())));
        return true;
    } else if (propertyName == "visibleArea") {
        if (values[0].asString() == "yes" || values[0].asString() == "no") {
            m_showBorder = values[0].asString() == "yes";
            return true;
        }
    } else if (propertyName == "colorMode") {
        if (values[0].asString() == "mono")
            setColorMode(false);
        else if (values[0].asString() == "color")
            setColorMode(true);
        else
            return false;
        return true;
    }

    return false;
}


string VectorRenderer::getPropertyStringValue(const string& propertyName)
{
    string res;

    res = EmuObject::getPropertyStringValue(propertyName);
    if (res != "")
        return res;

    if (propertyName == "visibleArea") {
        return m_showBorder ? "yes" : "no";
    } else if (propertyName == "colorMode") {
        return m_colorMode ? "color" : "mono";
    } else if (propertyName == "crtMode") {
        if (m_mode512pxLatched)
            return u8"512\u00D7256@50.08Hz";
        else
            return u8"256\u00D7256@50.08Hz";
        }

    return "";
}


string VectorRenderer::getDebugInfo()
{
    advanceTo(m_platform->getCpu()->getClock());

    // some magic
    int pixel = (m_curFramePixel + 768 * 312 - 301) % (768 * 312);

    int line = pixel / 768;
    int pos = pixel % 768;

    stringstream ss;
    ss << "CRT:" << "\n";
    ss << "L:" << line;
    ss << " P:" << pos << "\n";
    return ss.str();
}


bool VectorFileLoader::loadFile(const std::string& fileName, bool run)
{
    auto periodPos = fileName.find_last_of(".");
    string ext = periodPos != string::npos ? fileName.substr(periodPos) : fileName;
    transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (ext == ".fdd") {
        if (!emuSetPropertyValue(m_platform->getName() + ".diskA", "fileName", fileName))
            return false;

        Cpu8080Compatible* cpu = static_cast<Cpu8080Compatible*>(m_platform->getCpu());
        static_cast<VectorAddrSpace*>(m_platform->getCpu()->getAddrSpace())->enableRom();
        static_cast<Cpu8080Compatible*>(m_platform->getCpu())->setPC(0);
        static_cast<VectorAddrSpace*>(m_platform->getCpu()->getAddrSpace())->enableRom();
        g_emulation->exec((int64_t)cpu->getKDiv() * 25000000, true);

        if (run) {
            m_platform->reset();
            static_cast<VectorAddrSpace*>(m_platform->getCpu()->getAddrSpace())->disableRom();
        }
        return true;
    } else if (ext == ".wav") {
        Cpu8080Compatible* cpu = static_cast<Cpu8080Compatible*>(m_platform->getCpu());
        static_cast<VectorAddrSpace*>(m_platform->getCpu()->getAddrSpace())->enableRom();
        static_cast<Cpu8080Compatible*>(m_platform->getCpu())->setPC(0);
        Keyboard* kbd = m_platform->getKeyboard();
        kbd->processKey(EK_F1, true);
        g_emulation->exec((int64_t)cpu->getKDiv() * 2200000, true);
        kbd->resetKeys();

        g_emulation->getWavReader()->loadFile(fileName);

        return true;
    }

    int fileSize;
    uint8_t* buf = palReadFile(fileName, fileSize, false);
    if (!buf)
        return false;

    /*if (fileSize > 32768 - 256) {  // review
        delete[] buf;
        return false;
    }*/

    bool basFile = false;

    uint8_t* ptr = buf;

    uint16_t begAddr = 0x100;

    // check for "r0m"
    if (fileName.size() >= 4) {
        string ext = fileName.substr(fileName.size() - 4, 4);
        if (ext == ".r0m" || ext == ".R0M")
            begAddr = 0;
        else if (ext == ".bas" || ext == ".BAS" || ext == ".cas" || ext == ".CAS")
            basFile = true;
    }

    Cpu8080Compatible* cpu = static_cast<Cpu8080Compatible*>(m_platform->getCpu());
    VectorAddrSpace* as = static_cast<VectorAddrSpace*>(cpu->getAddrSpace());
    m_platform->reset();
    as->enableRom();
    cpu->disableHooks();
    g_emulation->exec(int64_t(cpu->getKDiv()) * m_skipTicks, true);
    cpu->enableHooks();

    for (unsigned i = 0; i < 0x100; i++)
        m_as->writeByte(i, 0x00);

    if (!basFile)
        for (int i = 0; i < fileSize; i++) {
            uint16_t addr = begAddr + i;
            m_as->writeByte(addr, *ptr++);
            if (!run && (addr & 0xFF) == 0) {
                // paint block
                int block = addr >> 8;
                uint16_t blockAddr = 0xC018 + (block % 32) * 0x100 + (block / 32) * 0x18;
                for (int i = 0; i < 8; i++)
                    m_as->writeByte(blockAddr + i, 0x7E);
            }
        }
    else {
        // check for CAS
        if (fileSize >= 14 && ptr[0] == 0xD3 && ptr[1] == 0xD3 && ptr[2] == 0xD3 && ptr[3] == 0xD3) {
            // Cas file
            while (fileSize && *ptr != 0xE6) {
                ptr++;
                fileSize--;
            }

            if (fileSize < 7) {
                delete[] buf;
                return false;
            }

            ptr += 5;
            fileSize -= 5;
        }

        for (int i = 0; i < 0x39c6; i++)
            m_as->writeByte(0x0100 + i, as->readByte(0x08C5 + i));
        as->disableRom();
        cpu->setPC(begAddr);
        cpu->setIFF(false);
        cpu->disableHooks();
        g_emulation->exec(int64_t(cpu->getKDiv()) * 4000000, true);
        cpu->enableHooks();
        m_as->writeByte(0x4300, 0);

        uint16_t addr, nextAddr;
        addr = nextAddr = 0x4301;
        for(;;) {
            if (addr == nextAddr + 1)
                nextAddr = (ptr[0] << 8) | ptr[-1];
            m_as->writeByte(addr++, *ptr++);
            fileSize--;
            if (nextAddr == 0 || fileSize == 0 || addr >= 0x7EFF)
                break;
        }
        m_as->writeByte(0x4045, addr & 0xFF);
        m_as->writeByte(0x4046, addr >> 8);
        m_as->writeByte(0x4047, addr & 0xFF);
        m_as->writeByte(0x4048, addr >> 8);
        m_as->writeByte(0x4049, addr & 0xFF);
        m_as->writeByte(0x404A, addr >> 8);
        delete[] buf;

        if (run) {
            m_as->writeByte(0x3DBF, 'R');
            m_as->writeByte(0x3DC0, 'U');
            m_as->writeByte(0x3DC1, 'N');
            m_as->writeByte(0x3DC2, '\r');
            m_as->writeByte(0x3DB8, 4);
            m_as->writeByte(0x3DB9, 4);
            m_as->writeByte(0x3DBA, 0);
        }

        return true;
    }


    delete[] buf;

    if (run) {
        as->disableRom();
        cpu->setPC(begAddr);
        cpu->setIFF(false);
    } else {
        as->enableRom();
        cpu->setPC(0xDF);
        //cpu->setSP(0xDCF0);
    }

    return true;
}


// Port 01
void VectorPpi8255Circuit::setPortC(uint8_t value)
{
#ifdef VECTOR_MODEM
    bh_pc3((value >> 3) & 1);       // конец загрузки подставного загрузчика: мигание РУС/ЛАТ (fakerom.v)
#endif
    m_tapeSoundSource->setValue(value & 1);
    m_platform->getCore()->tapeOut(value & 1);
}


// Port 02
void VectorPpi8255Circuit::setPortB(uint8_t value)
{
    // order is important!
    m_renderer->set512pxMode(value & 0x10);
    m_renderer->setBorderColor(value & 0x0f);
}


// Port 03
void VectorPpi8255Circuit::setPortA(uint8_t value)
{
    m_renderer->setLineOffset(value);
    m_kbd->setMatrixMask(value);
}


uint8_t VectorPpi8255Circuit::getPortB()
{
    return m_kbd->getMatrixData();
}


uint8_t VectorPpi8255Circuit::getPortC()
{
    return (m_kbd->getCtrlKeys() & 0xEF) | (g_emulation->getWavReader()->getCurValue() ? 0x10 : 0x00);
}


bool VectorPpi8255Circuit::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (Ppi8255Circuit::setProperty(propertyName, values))
        return true;

    if (propertyName == "crtRenderer") {
        attachRenderer(static_cast<VectorRenderer*>(g_emulation->findObject(values[0].asString())));
        return true;
    } else if (propertyName == "keyboard") {
        attachKeyboard(static_cast<VectorKeyboard*>(g_emulation->findObject(values[0].asString())));
        return true;
    } else if (propertyName == "tapeSoundSource") {
        m_tapeSoundSource = static_cast<GeneralSoundSource*>(g_emulation->findObject(values[0].asString()));
        return true;
    }
    return false;
}


void VectorColorRegister::writeByte(int, uint8_t value)
{
    m_renderer->setPaletteColor(value);
}


bool VectorColorRegister::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "crtRenderer") {
        attachRenderer(static_cast<VectorRenderer*>(g_emulation->findObject(values[0].asString())));
        return true;
    }
    return false;
}


VectorMouse::VectorMouse()
{
    setScreenSize(512, 256);
    useActivityTimeout(0);
}


// The controller is enabled by the program and, if activityTimeout is set, the program has accessed
// the port recently: a program that exits without disabling the mouse doesn't keep the pointer captured
bool VectorMouse::isMouseActive()
{
    return m_enabled && MouseDevice::isMouseActive();
}


bool VectorMouse::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (MouseDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "crtRenderer") {
        m_renderer = static_cast<VectorRenderer*>(g_emulation->findObject(values[0].asString()));
        return true;
    }
    return false;
}


void VectorMouse::initConnections()
{
    MouseDevice::initConnections();
    REG_INPUT("control", VectorMouse::control);
    REG_INPUT("query", VectorMouse::query);
    REG_OUTPUT("data", m_dataOutput);
}


void VectorMouse::resetRegs()
{
    m_xLsb = 0;
    m_wheel = 0;
    for (int& a : m_acc)
        a = 0;
}


void VectorMouse::reset()
{
    MouseDevice::reset();
    m_reg = 15;
    m_enabled = false;   // после сброса управляющий байт FFh: контроллер выключен
    resetRegs();
}


// Port write
void VectorMouse::control(uint8_t value)
{
    markActivity();
    m_reg = value & 0x0F;
    if (value & 0x20) {
        m_enabled = false;
        resetRegs();
    } else if (!m_enabled) {
        // the coordinates are where the host pointer is (MouseDevice keeps it while disabled too)
        m_enabled = true;
        for (int& a : m_acc)
            a = 0;
    }
}


// Port read: the value goes to the Register input before the Register returns it
void VectorMouse::query(int)
{
    markActivity();
    m_dataOutput->setValue(readReg());
}


static uint8_t takeDelta(int& acc, int div, int lo, int hi)
{
    int v = acc / div;
    if (v < lo)
        v = lo;
    else if (v > hi)
        v = hi;
    acc -= v * div;   // что не влезло, отдаётся следующими чтениями
    return uint8_t(v);
}


static uint8_t takeDeltaDir(int& acc, int div)
{
    int8_t v = int8_t(takeDelta(acc, div, -127, 127));
    return v < 0 ? uint8_t(0x80 | -v) : uint8_t(v);
}


uint8_t VectorMouse::readReg()
{
    // the disabled controller keeps the coordinates at the center
    int x = m_enabled ? pointerX() : 256;
    int y = m_enabled ? pointerY() : 128;

    switch (m_reg) {
    case 0:
        return (buttons() & 1 ? 0x80 : 0) | (buttons() & 2 ? 0x40 : 0) | (buttons() & 4 ? 0x20 : 0) | m_xLsb;
    case 1:
        m_xLsb = x & 1;
        return uint8_t(x >> 1);
    case 2:
        return uint8_t(y);
    case 3:
        return takeDelta(m_wheel, 1, -128, 127);   // шаги колеса с прошлого чтения, как смещения 4, 5
    case 4:
        return takeDelta(m_acc[0], 2, -128, 127);
    case 5:
        return takeDelta(m_acc[1], 1, -128, 127);
    case 6:
        return takeDeltaDir(m_acc[2], 2);
    case 7:
        return takeDeltaDir(m_acc[3], 1);
    case 8:
        return uint8_t(buttons());
    case 9:
        return takeDelta(m_acc[4], 2, -127, 127);
    case 10:
        return takeDelta(m_acc[5], 1, -127, 127);
    case 15:
        return 0x6D;
    default:
        return 0;
    }
}


// A frame pixel is a 512-mode point; the border doesn't belong to the screen
bool VectorMouse::frameToMouse(int fx, int fy, int& x, int& y)
{
    int row;
    if (!m_renderer || !m_renderer->frameToScreen(fx, fy, x, row))
        return false;
    y = 255 - row;
    return true;
}


void VectorMouse::onMove(int dx, int dy)
{
    // накопитель регистра, который программа не читает, иначе растёт без предела
    for (int i = 0; i < 6; i += 2) {
        m_acc[i] = std::max(-moveLimitX(), std::min(m_acc[i] + dx, moveLimitX()));
        m_acc[i + 1] = std::max(-moveLimitY(), std::min(m_acc[i + 1] + dy, moveLimitY()));
    }
}


void VectorMouse::onWheel(int steps)
{
    // программа, что не читает колесо, копила бы без предела: больше байта копить незачем
    m_wheel = std::max(-128, std::min(m_wheel + steps, 127));
}


std::string VectorMouse::getMouseInfoExt()
{
    std::ostringstream oss;
    oss << "reg=" << int(m_reg) << " wheel=" << int(m_wheel)
        << " acc=" << m_acc[0] << "," << m_acc[1] << "," << m_acc[2] << "," << m_acc[3] << "," << m_acc[4] << "," << m_acc[5];
    return oss.str();
}


VectorKeyboard::VectorKeyboard()
{
    VectorKeyboard::resetKeys();
}


void VectorKeyboard::resetKeys()
{
    for (int i = 0; i < 8; i++)
        m_keys[i] = 0;
    m_ctrlKeys = 0;
}


void VectorKeyboard::processKey(EmuKey key, bool isPressed)
{
    if (key == EK_NONE)
        return;

    int i, j;

    // Основная матрица
    for (i = 0; i < 8; i++)
        for (j = 0; j < 8; j++)
            if (key == m_keyMatrix[i][j])
                goto found;

    // Управляющие клавиши
    for (i = 0; i < 8; i++)
        if (m_ctrlKeyMatrix[i] == key) {
            if (isPressed)
                m_ctrlKeys |= (1 << i);
            else
                m_ctrlKeys &= ~(1 << i);
        }
    return;

found:
    if (isPressed)
        m_keys[i] |= (1 << j);
    else
        m_keys[i] &= ~(1 << j);
}


uint8_t VectorKeyboard::getMatrixData()
{
    uint8_t val = 0;
    uint8_t mask = m_mask;
    for (int i=0; i<8; i++) {
        if (mask & 1)
            val |= m_keys[i];
        mask >>= 1;
    }
    return ~val;
}




bool VectorKbdLayout::processSpecialKeys(PalKeyCode keyCode, bool pressed)
{
    if (!pressed)
        return false;

    if (keyCode == PK_F11) {
        m_platform->getKeyboard()->disableKeysReset();
        m_platform->reset();
        m_platform->getKeyboard()->enableKeysReset();
        static_cast<VectorAddrSpace*>(m_platform->getCpu()->getAddrSpace())->enableRom();
        //static_cast<Cpu8080Compatible*>(m_platform->getCpu())->setPC(0);
        // ComboLite: при настройке boot = «и после ВВОД» вместо ПЗУ -- подставной загрузчик
        if (VectorModem* modem = VectorModem::instance())
            modem->boardVvod(false);
        return true;
    } else if (keyCode == PK_F12) {
        m_platform->getKeyboard()->disableKeysReset();
        m_platform->reset();
        m_platform->getKeyboard()->enableKeysReset();
        static_cast<VectorAddrSpace*>(m_platform->getCpu()->getAddrSpace())->disableRom();
        //static_cast<Cpu8080Compatible*>(m_platform->getCpu())->setPC(0);
        return true;
    }
    return false;
}


// РУС/ЛАТ ещё и на правый Alt с правым Cmd. Штатно она посажена только на правый
// Ctrl, Insert и ноль нумпада (KbdLayout.cpp, translateCommonKeys) -- на
// клавиатурах Apple нет ни одной из трёх, и переключить алфавит нечем.
// «Умная» раскладка тут не выручает: для семейства РК юникодный переводчик
// гасит признак языка (lang = false в RkKbdLayout::translateUnicodeKey) и
// посылает русскую букву как латинскую клавишу с СС. У штатной МикроДОС СС и
// выбирает алфавит, а у той, что стоит на T-72, переключение регистров
// переделано: СС -- это регистр, алфавит переключает только РУС/ЛАТ.
EmuKey VectorKbdLayout::translateKey(PalKeyCode keyCode)
{
    if (keyCode == PK_RALT || keyCode == PK_RWIN)
        return EK_LANG;
    return RkKbdLayout::translateKey(keyCode);
}


bool VectorRamDiskSelector::setProperty(const string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "addrSpace") {
        attachVectorAddrSpace(static_cast<VectorAddrSpace*>(g_emulation->findObject(values[0].asString())));
        return true;
    } else if (propertyName == "diskNum") {
        int diskNum = values[0].asInt();
        if (diskNum == 0 || diskNum == 1) {
            m_diskNum = diskNum;
            return true;
        }
    }

    return false;
}


void VectorRamDiskSelector::writeByte(int, uint8_t value)
{
    m_lastValue = value;
    if (m_vectorAddrSpace)
        m_vectorAddrSpace->ramDiskControl(m_diskNum, ((value & 0x40) >> 6) | ((value & 0x20) >> 4) | ((value & 0x20) >> 3) | ((value & 0x80) >> 4), value & 0x10, value & 0x3, (value >> 2) & 0x3);
}


bool VectorEramSelector::setProperty(const string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "addrSpace") {
        attachVectorAddrSpace(static_cast<VectorAddrSpace*>(g_emulation->findObject(values[0].asString())));
        return true;
    }

    return false;
}


void VectorEramSelector::writeByte(int, uint8_t value)
{
    int start, end, segment;
    if (value & 4) {
        start = 0x0000;
        end = 0xFFFF;
    } else switch (value & 3) {
    case 0:
        start = 0xA000;
        end = 0xDFFF;
        break;
    case 1:
        start = 0x8000;
        end = 0xDFFF;
        break;
    case 2:
        start = 0x8000;
        end = 0xFFFF;
        break;
    default: // case 3
        start = 0x0100;
        end = 0x7FFF;
    }
    segment = (value >> 3) & 7;

    if (m_vectorAddrSpace)
        m_vectorAddrSpace->eramControl(segment, start, end);
}


void VectorFddControlRegister::writeByte(int, uint8_t value)
{
    m_fdc->setDrive(value & 1);
    m_fdc->setHead(((value & 0x4) >> 2) ^ 1);
}


bool VectorFddControlRegister::setProperty(const string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "fdc") {
        attachFdc1793(static_cast<Fdc1793*>(g_emulation->findObject(values[0].asString())));
        return true;
    }

    return false;
}


bool VectorPpi8255Circuit2::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (Ppi8255Circuit::setProperty(propertyName, values))
        return true;

    if (propertyName == "covox") {
        attachCovox(static_cast<Covox*>(g_emulation->findObject(values[0].asString())));
        return true;
    }
    return false;
}


void VectorPpi8255Circuit2::setPortA(uint8_t value)
{
    if (m_covox) {
        m_covox->setValue(value >> 1);
    }

    m_printerData = value;
}


void VectorPpi8255Circuit2::setPortC(uint8_t value)
{
    bool newStrobe = value & 0x10;
    if (m_printerStrobe && !newStrobe) {
        g_emulation->getPrnWriter()->printByte(m_printerData);
    }
    m_printerStrobe = newStrobe;
}


bool VectorHddRegisters::setProperty(const string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "ataDrive") {
        attachAtaDrive(static_cast<AtaDrive*>(g_emulation->findObject(values[0].asString())));
        return true;
    }

    return false;
}


void VectorHddRegisters::writeByte(int addr, uint8_t value)
{
    if (!m_ataDrive)
        return;

    if (addr == 8) {
        m_highW = value;
        return;
    }

    addr &= 7;

    if (addr == 0)
        m_ataDrive->writeReg(addr, value | m_highW << 8);
    else
        m_ataDrive->writeReg(addr, value);
}


uint8_t VectorHddRegisters::readByte(int addr)
{
    if (!m_ataDrive)
        return 0xFF;

    if (addr == 8)
        return m_highR;

    addr &= 7;

    uint16_t read = m_ataDrive->readReg(addr);
    if (addr == 0)
        m_highR = read >> 8;
    return read & 0x00FF;
}


// ---------------------------------------------------------------- модем ComboLite

#ifdef VECTOR_MODEM
extern "C" {
    int  sim_in(int port);
    void sim_out(int port, int val);
    void sim_esp(unsigned now_ms);
    void sim_init(void);
    extern int     (*sim_palette)(uint8_t pal[17]);
    extern uint8_t (*sim_kvaz)(void);
}

// Код ESP один на процесс: откуда брать палитру и регистр 10h для DIAG.
static VectorRenderer* s_modemRenderer = nullptr;
static VectorRamDiskSelector* s_modemRamDisk = nullptr;

static int modemPalette(uint8_t pal[17])
{
    for (int i = 0; i < 16; i++)
        pal[i] = s_modemRenderer ? s_modemRenderer->rawPalette()[i] : 0;
    pal[16] = 0;
    return 0;
}

static uint8_t modemKvaz()
{
    return s_modemRamDisk ? s_modemRamDisk->lastValue() : 0;
}
#endif


static VectorModem* s_modemInstance = nullptr;

VectorModem* VectorModem::instance()
{
    return s_modemInstance;
}


VectorModem::VectorModem()
{
    s_modemInstance = this;
#ifdef VECTOR_MODEM
    sim_palette = modemPalette;
    sim_kvaz = modemKvaz;
    sim_init();
#endif
}


bool VectorModem::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "crtRenderer") {
        m_renderer = static_cast<VectorRenderer*>(g_emulation->findObject(values[0].asString()));
#ifdef VECTOR_MODEM
        s_modemRenderer = m_renderer;
#endif
        return true;
    } else if (propertyName == "ramDiskSelector") {
        m_ramDiskSelector = static_cast<VectorRamDiskSelector*>(g_emulation->findObject(values[0].asString()));
#ifdef VECTOR_MODEM
        s_modemRamDisk = m_ramDiskSelector;
#endif
        return true;
    } else if (propertyName == "addrSpace") {
        m_addrSpace = static_cast<VectorAddrSpace*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "kvaz") {
        m_kvaz = static_cast<AddressableDevice*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "mixAy") {
        m_mixAy = static_cast<SoundSource*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "mixPit") {
        m_mixPit = static_cast<SoundSource*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "mixPc0") {
        m_mixPc0 = static_cast<SoundSource*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "mixCovox") {
        m_mixCovox = static_cast<SoundSource*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "mixPcm") {
        m_mixPcm = static_cast<VectorPcm*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "sdDir") {          // «карта» платы: *.edd и fdd/*.fdd для списков образов настройки
        m_sdDir = values[0].asString();
        return true;
    } else if (propertyName == "settingsFile") {   // настройки платы (по умолчанию vector/combolite.settings у программы)
        m_settingsFile = values[0].asString();
        return true;
    } else if (propertyName == "boot") {           // rom|power|vvod: поверх файла настроек, в него не пишется
        m_boot = values[0].asString();
        return true;
    }
    return false;
}


// ПЛАТА rev5: подставной загрузчик, настройка с «Вектора», настройки платы между запусками
// (combolite/setuphost.h). Квазидиск 1 -- память ramDiskMem, окно загрузчика -- VectorAddrSpace.
void VectorModem::kvazDump(uint8_t* dst)
{
    if (!m_kvaz)
        return;
    for (int i = 0; i < 0x40000; i++)
        dst[i] = m_kvaz->readByte(i);
}


void VectorModem::kvazFill(const uint8_t* src)
{
    if (!m_kvaz)
        return;
    for (int i = 0; i < 0x40000; i++)
        m_kvaz->writeByte(i, src[i]);
}


void VectorModem::boardReset(int how)
{
#ifdef VECTOR_MODEM
    if (!m_addrSpace)
        return;
    Keyboard* kbd = m_platform->getKeyboard();
    kbd->disableKeysReset();
    m_platform->reset();
    kbd->enableKeysReset();
    if (how == BH_RST_ROM) {
        m_addrSpace->enableRom();
    } else if (how == BH_RST_LOADER) {
        m_addrSpace->disableRom();
        m_addrSpace->setLoaderWindow(bh_window());
        m_addrSpace->openLoaderWindow(true);
        bh_loader_started();
    } else {
        m_addrSpace->disableRom();
    }
    bh_mix_reset();
#else
    (void)how;
#endif
}


// ВВОД с клавиатуры (power = false) или включение: при настройке boot = подставной загрузчик
// машина идёт в него, а не в ПЗУ. Вызывать после сброса с включённым ПЗУ.
bool VectorModem::boardVvod(bool power)
{
#ifdef VECTOR_MODEM
    if (!m_setupInit || !m_addrSpace || !bh_vvod_loader(power ? 1 : 0))
        return false;
    m_addrSpace->disableRom();
    m_addrSpace->setLoaderWindow(bh_window());
    m_addrSpace->openLoaderWindow(true);
    bh_loader_started();
    return true;
#else
    (void)power;
    return false;
#endif
}


void VectorModem::setupInit()
{
    m_setupInit = true;
#ifdef VECTOR_MODEM
    if (!m_addrSpace || !m_kvaz)
        return;                     // без квазидиска плата rev5 не ставится: настройке негде жить
    static bh_host_t host;
    host.kd_dump = [](uint8_t* dst) { if (VectorModem* m = VectorModem::instance()) m->kvazDump(dst); };
    host.kd_fill = [](const uint8_t* src) { if (VectorModem* m = VectorModem::instance()) m->kvazFill(src); };
    host.kd_reload = nullptr;       // образы .edd Emu80 грузит сам по запросу хозяина
    host.reset = [](int how) { if (VectorModem* m = VectorModem::instance()) m->boardReset(how); };

    string settings = m_settingsFile;
    if (const char* e = getenv("COMBOLITE_SETTINGS"))
        settings = e;
    else if (settings.empty())
        settings = palGetBasePath() + "vector/combolite.settings";
    string sd = m_sdDir;
    if (const char* e = getenv("COMBOLITE_SD"))
        sd = e;
    string boot = m_boot;
    if (const char* e = getenv("COMBOLITE_BOOT"))
        boot = e;
    int bootNum = boot == "rom" ? 0 : boot == "power" ? 1 : boot == "vvod" ? 2 : -1;
    bh_init(&host, settings.c_str(), sd.empty() ? nullptr : sd.c_str(), bootNum);
    // включение: при настройке boot = подставной загрузчик машина стартует с него
    if (bh_vvod_loader(1))
        boardReset(BH_RST_LOADER);
#endif
}


// Громкость источников смесителя платы (порт 3Dh и SETUP.COM): 15 -- полная, ступень 3 дБ.
void VectorModem::applyMix()
{
#ifdef VECTOR_MODEM
    if (!m_setupInit || bh_mix_serial() == m_mixSeen)
        return;
    m_mixSeen = bh_mix_serial();
    if (m_mixAy) {
        Psg3910SoundSource* ay = static_cast<Psg3910SoundSource*>(m_mixAy);
        for (int ch = 0; ch < 3; ch++)
            ay->setChannelGain(ch, bh_mix_gain(ch));
    }
    if (m_mixPit)
        m_mixPit->setMixGain(bh_mix_gain(3));
    if (m_mixPc0)
        m_mixPc0->setMixGain(bh_mix_gain(4));
    if (m_mixPcm)
        m_mixPcm->setMixLevels(bh_mix_gain(5), bh_mix_gain(6));
    if (m_mixCovox)
        m_mixCovox->setMixGain(bh_mix_gain(7));
#endif
}


// Опрос ESP: время ESP -- миллисекунды времени «Вектора».
void VectorModem::poll()
{
#ifdef VECTOR_MODEM
    uint64_t ticksPerMs = g_emulation->getFrequency() / 1000;
    sim_esp(unsigned(g_emulation->getCurClock() / (ticksPerMs ? ticksPerMs : 1)));
    // раз в 20 мс времени «Вектора»: просьбы платы о сбросе, сохранение настроек, громкость
    static unsigned n = 0;
    if (m_setupInit && ++n % 40 == 0) {
        bh_frame();
        applyMix();
    }
#endif
}


// Как на плате: ESP смотрит в канал раз в полмиллисекунды.
void VectorModem::operate()
{
    if (!m_setupInit)
        setupInit();
    poll();
    m_curClock += g_emulation->getFrequency() / 2000;
}


uint8_t VectorModem::readByte(int addr)
{
#ifdef VECTOR_MODEM
    return uint8_t(sim_in(0x28 + addr));
#else
    (void)addr;
    return 0xFF;
#endif
}


void VectorModem::writeByte(int addr, uint8_t value)
{
#ifdef VECTOR_MODEM
    sim_out(0x28 + addr, value);
#else
    (void)addr;
    (void)value;
#endif
}


// ---------------------------------------------------------------- проигрыватель PCM ComboLite

#ifdef VECTOR_PCM
#include "combolite/pcm_host.h"

// Код ESP один на процесс: откуда брать ОЗУ для длинных команд.
static VectorPcm* s_pcm = nullptr;

static int pcmMemRead(void*, uint16_t a, uint8_t* dst, int n)
{
    AddressableDevice* ram = s_pcm ? s_pcm->ram() : nullptr;
    if (!ram)
        return -1;
    for (int i = 0; i < n; i++)
        dst[i] = ram->readByte(uint16_t(a + i));
    return 0;
}
#endif


VectorPcm::VectorPcm()
{
    m_snd = new VectorPcmSoundSource;
    // полная шкала PCM -- как канал AY A (1,5 шкалы источника): веса смесителя
    // платы, hdl/audio.v; таймер и PC0 -- 399 в vector.conf
    m_snd->setVolume(199);                  // 75 * 2,66: уровень платы (vector.conf)
    m_snd->setDcBlock(true);
#ifdef VECTOR_PCM
    s_pcm = this;
#endif
}


VectorPcm::~VectorPcm()
{
#ifdef VECTOR_PCM
    if (s_pcm == this)
        s_pcm = nullptr;
#endif
    delete m_snd;
}


bool VectorPcm::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;

    if (propertyName == "ram") {
        m_ram = static_cast<AddressableDevice*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "musicDir") {
        m_musicDir = values[0].asString();
        return true;
    }
    return false;
}


// Папка дорожек: musicDir из конфига, иначе $COMBOLITE_MUSIC, иначе ~/Music/ComboLite.
void VectorPcm::start()
{
    m_started = true;
#ifdef VECTOR_PCM
    std::string dir = m_musicDir;
    if (dir.empty()) {
        const char* env = getenv("COMBOLITE_MUSIC");
        const char* home = getenv("HOME");
        if (env && *env)
            dir = env;
        else if (home)
            dir = std::string(home) + "/Music/ComboLite";
    } else if (dir[0] == '~') {
        const char* home = getenv("HOME");
        dir = std::string(home ? home : "") + dir.substr(1);
    }
    pcm_host_init(dir.c_str(), pcmMemRead, nullptr);
#endif
}


// Отсчёт 44 092 раза в секунду времени «Вектора» (такт ПЛИС), заодно -- опрос ESP.
void VectorPcm::operate()
{
    if (!m_started)
        start();
#ifdef VECTOR_PCM
    int16_t l, r;
    pcm_host_step(&l, &r);
    m_snd->setValue(l, r);
#endif
    m_frac += g_emulation->getFrequency();
    m_curClock += m_frac / 44092;
    m_frac %= 44092;
}


uint8_t VectorPcm::readByte(int addr)
{
#ifdef VECTOR_MODEM
    if (addr == 1)                          // порт 3Dh: громкость источников смесителя платы
        return uint8_t(bh_mix_in());
#else
    (void)addr;
#endif
#ifdef VECTOR_PCM
    if (!m_started)
        start();
    return pcm_host_in();
#else
    return 0xFF;
#endif
}


void VectorPcm::writeByte(int addr, uint8_t value)
{
#ifdef VECTOR_MODEM
    if (addr == 1) {
        bh_mix_out(value);
        return;
    }
#else
    (void)addr;
#endif
#ifdef VECTOR_PCM
    if (!m_started)
        start();
    pcm_host_out(value);
#else
    (void)value;
#endif
}


void VectorPcm::setMixLevels(double l, double r)
{
    m_snd->setLevels(l, r);
}


// Как Covox: значение за время между отсчётами микшера -- среднее по тактам.
void VectorPcmSoundSource::updateStats()
{
    uint64_t curClock = g_emulation->getCurClock();
    int64_t clocks = curClock - m_prevClock;
    m_sumL += clocks * m_l;
    m_sumR += clocks * m_r;
    m_prevClock = curClock;
}


void VectorPcmSoundSource::setValue(int l, int r)
{
    updateStats();
    m_l = l;
    m_r = r;
}


StereoSample VectorPcmSoundSource::getSample()
{
    updateStats();
    StereoSample res = {0, 0};
    uint64_t ticks = g_emulation->getCurClock() - m_initClock;
    if (ticks) {
        // полная шкала PCM (+-32767) -- полная шкала источника (MAX_SND_AMP)
        res.left = int(int(m_sumL * MAX_SND_AMP / 32768 / int64_t(ticks)) * m_ampFactor / 100 * m_gainL);
        res.right = int(int(m_sumR * MAX_SND_AMP / 32768 / int64_t(ticks)) * m_ampFactor / 100 * m_gainR);
    }
    m_sumL = m_sumR = 0;
    m_initClock = g_emulation->getCurClock();
    return res;
}


// ---- ComboLite rev5: двойной буфер VGA и блиттер (порт 3Fh), см. Vector.h ----
#ifdef VECTOR_BLIT
#include "combolite/blit_host.h"
#define BH static_cast<BlitHost*>(m_blit)
#endif

VectorVgaDbuf* VectorVgaDbuf::s_inst = nullptr;

void VectorVgaDbuf::setupBlit()
{
#ifdef VECTOR_BLIT
    if (m_blit || !m_present)
        return;
    BlitHost* h = new BlitHost;
    m_blit = h;
    m_lsnap[0] = new uint8_t[256 * BLIT_ROW_BYTES]();
    m_lsnap[1] = new uint8_t[256 * BLIT_ROW_BYTES]();
    m_llive = new uint8_t[256 * BLIT_ROW_BYTES]();
    h->cpu_hz = g_emulation->getFrequency();
    AddressableDevice** kd = m_kd;
    AddressableDevice* ram = m_ram;
    h->kd_rd = [kd, ram](int p, uint16_t a) -> uint8_t {
        if (p == BLIT_PAGE_VRAM)             // кольцо в зеркале: основное ОЗУ 8000h..FFFFh
            return ram->readByte(a);
        AddressableDevice* d = kd[(p >> 2) & 1];
        return d ? d->readByte((p & 3) * 0x10000 + a) : 0xFF;
    };
    h->kd_wr = [kd](int p, uint16_t a, uint8_t v) {
        if (p == BLIT_PAGE_VRAM)
            return;
        AddressableDevice* d = kd[(p >> 2) & 1];
        if (d) d->writeByte((p & 3) * 0x10000 + a, v);
    };
    if (const char* e = getenv("EMU80_BLIT")) m_blitter = *e != '0';
    if (const char* e = getenv("EMU80_BLIT_WAIT")) h->wait_esp = *e != '0';
    if (const char* e = getenv("EMU80_BLIT_TAKE_US")) h->take_us = atoi(e);
    h->esp_alive = m_blitter;
    h->init();
#else
    m_blitter = false;
#endif
}


// запись процессора в квазидиск (страница 0..7) или в видеоОЗУ (страница 8, BLIT_PAGE_VRAM): кэш картинок ESP и сторож
// кольца (ред. 3.9: после OUT 3Fh,7 в кольцо и заголовок не писать, пока «кадр готов» не снят)
void VectorVgaDbuf::kdWrite(int page, int addr, int pc)
{
#ifdef VECTOR_BLIT
    if (!m_blit)
        return;
    if (page < 8)
        BH->kd_write(page, (uint32_t)addr);
    if (m_layerOn && busy())
        BH->guard_write(page, (uint16_t)addr, pc, true, g_emulation->getCurClock());
#else
    (void)page; (void)addr; (void)pc;
#endif
}


// следующий вызов operate(): проход снимка, переход показа, ESP (ящик, команды, опрос кольца)
void VectorVgaDbuf::resched()
{
    uint64_t next = (uint64_t)-1;
    if (m_phase == 1)
        next = m_rowAt;
    else if (m_phase == 2)
        next = m_switchAt;
#ifdef VECTOR_BLIT
    if (m_blit && m_blitter) {
        BlitHost* h = BH;
        uint64_t now = g_emulation->getCurClock();
        uint64_t b = (uint64_t)-1;
        b = h->next_event();                 // такт платы с ящиком или шаг задачи ESP (раз в 2 мс)
        if (b != (uint64_t)-1 && b <= now) b = now + 1;
        if (b < next) next = b;
    }
#endif
    m_curClock = next;
}

VectorVgaDbuf::VectorVgaDbuf()
{
    s_inst = this;
    const char* e = getenv("EMU80_VGA_DBUF");
    if (e && *e == '1')
        m_present = true;
    const char* x = getenv("EMU80_VGA_EXACT");
    if (x && *x == '1')
        m_exact = true;
}


VectorVgaDbuf::~VectorVgaDbuf()
{
    if (s_inst == this)
        s_inst = nullptr;
#ifdef VECTOR_BLIT
    delete BH;
#endif
    delete[] m_lsnap[0];
    delete[] m_lsnap[1];
    delete[] m_llive;
}


bool VectorVgaDbuf::setProperty(const std::string& propertyName, const EmuValuesList& values)
{
    if (AddressableDevice::setProperty(propertyName, values))
        return true;
    if (propertyName == "ram") {
        m_ram = static_cast<AddressableDevice*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "renderer") {
        m_renderer = dynamic_cast<VectorRenderer*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "present") {
        if (values[0].asString() == "yes" || values[0].asString() == "no") {
            const char* e = getenv("EMU80_VGA_DBUF");
            m_present = (e && *e) ? *e == '1' : values[0].asString() == "yes";
            return true;
        }
    } else if (propertyName == "hz") {
        m_hz = values[0].asInt();
        return true;
    } else if (propertyName == "exact") {      // yes -- картинка VGA по строкам, как у платы
        m_exact = values[0].asString() == "yes";
        return true;
    } else if (propertyName == "kd" || propertyName == "kd2") {   // квазидиски для ESP: страницы 0..3 / 4..7
        m_kd[propertyName == "kd2"] = static_cast<AddressableDevice*>(g_emulation->findObject(values[0].asString()));
        return true;
    } else if (propertyName == "blitter") {   // yes -- ESP с блиттером (разряд g), по умолчанию нет
        m_blitter = values[0].asString() == "yes";
        return true;
    }
    return false;
}


void VectorVgaDbuf::reset()
{
    m_mode = m_pendReady = false;            // сброс машины выключает режим
    m_phase = 0;
    m_busyFrom = 0;
    m_snapFull[0] = m_snapFull[1] = true;
    m_layerOn = false;
    m_hscroll = 0;                           // сброс машины -- прокрутка 0
    if (m_renderer)
        m_renderer->setHScroll(0);
#ifdef VECTOR_BLIT
    if (m_blit) BH->reset_machine();
#endif
    resched();
}


// строка y снимка: из видеопамяти в половину m_q, если она грязная для этой половины
bool VectorVgaDbuf::copyRow(int y)
{
    int r = (m_snapScroll[m_q] - y) & 0xFF;
    bool dirty = m_snapFull[m_q];
    for (int a = r; a < 0x8000 && !dirty; a += 256)
        dirty = m_half[m_q][a] != m_ram->readByte(0x8000 + a);
    if (dirty)
        for (int a = r; a < 0x8000; a += 256)
            m_half[m_q][a] = m_ram->readByte(0x8000 + a);
    return dirty;
}


void VectorVgaDbuf::start(uint64_t t)
{
    if (!m_busyFrom)
        m_busyFrom = t + 1;
#ifdef VECTOR_BLIT
    // «кадр готов для обоих слоёв»: снимок -- после того, как ESP выполнит кольцо
    if (m_layerOn && m_blit && BH->wait_esp)
        t = BH->drain(t);
#endif
    m_q = m_par ^ 1;
    m_lsnapOn[m_q] = m_layerOn;
    m_snapM512[m_q] = m_renderer && m_renderer->mode512();
#ifdef VECTOR_BLIT
    if (m_layerOn && m_blit)
        BH->snapshot(m_lsnap[m_q]);
#endif
    m_snapScroll[m_q] = m_renderer ? m_renderer->lineOffset() : 0xFF;
    m_snapHs[m_q] = (uint8_t)m_hscroll;
    for (int i = 0; i < 0x8000; i++)
        m_snap[m_q][i] = m_ram->readByte(0x8000 + i);
    m_phase = 1;
    m_row = 0;
    m_rowAt = t;
    m_curRows = 0;
    if (!m_busyFrom)
        m_busyFrom = t + 1;
    ++m_ready;
    resched();                               // operate() поведёт проход
}


// Как hdl/fb_snap.v: проход по строкам 0..255 (грязная -- 48 тактов 3 МГц, чистая -- 1), переход показа с начала
// следующего кадра VGA, отложенный «кадр готов» (очередь глубиной один) -- сразу после перехода
void VectorVgaDbuf::update()
{
    uint64_t f = g_emulation->getFrequency(), now = g_emulation->getCurClock();
    for (;;) {
        if (m_phase == 1) {
            while (m_row < 256 && m_rowAt <= now) {
                bool d = copyRow(m_row++);
                if (d)
                    ++m_curRows;
                m_rowAt += f * (d ? 48 : 1) / 3000000;
            }
            if (m_row < 256)
                return;
            m_snapFull[m_q] = false;
            m_lastRows = m_curRows;
            uint64_t period = f / m_hz;
            m_switchAt = (m_rowAt / period + 1) * period;
            m_phase = 2;
        }
        if (m_phase == 2) {
            if (now < m_switchAt)
                return;
            m_par = m_q;
            ++m_shown;
            m_phase = 0;
            if (!m_exact) {
                uint32_t d = 0;
                for (int i = 0; i < 0x8000; i++)
                    if (m_snap[m_par][i] != m_ram->readByte(0x8000 + i))
                        ++d;
                if (d) {
                    m_violBytes += d;
                    ++m_violFrames;
                }
            }
            if (m_pendReady) {
                m_pendReady = false;
                start(m_switchAt);
                continue;
            }
            if (m_busyFrom) {
                m_busyClocks += m_switchAt - (m_busyFrom - 1);
                m_busyFrom = 0;
            }
        }
        return;
    }
}


void VectorVgaDbuf::operate()
{
    update();
#ifdef VECTOR_BLIT
    if (m_blit) BH->advance(g_emulation->getCurClock());
#endif
    resched();
}


void VectorVgaDbuf::ready()
{
    if (busy()) {
        ++m_readyBusy;                       // в очередь глубиной один (несколько сливаются) -- справка
        m_pendReady = true;
        return;
    }
    start(g_emulation->getCurClock());
    update();
}


uint8_t VectorVgaDbuf::readByte(int)
{
    if (!m_present || !m_ram)
        return 0xFF;
    setupBlit();
    update();
    int mg = 0;
#ifdef VECTOR_BLIT
    if (m_blit) mg = BH->in_bits(g_emulation->getCurClock());
#endif
    resched();
    return 0x50 | mg | (busy() ? 2 : 0) | (m_mode ? 1 : 0);
}


void VectorVgaDbuf::writeByte(int addr, uint8_t value)
{
    if (!m_present || !m_ram)
        return;
    setupBlit();
    if (addr == 1) {                         // OUT 3Bh (writeRange ..., 1): горизонтальная прокрутка -- только rev5
        ++m_out3b;
        m_hscroll = value;
        if (m_renderer)
            m_renderer->setHScroll(value);
        return;
    }
    update();
    if (value & 0x80) {                      // почтовый ящик ESP
#ifdef VECTOR_BLIT
        if (m_blit) BH->mbox_write(g_emulation->getCurClock(), value);
#endif
        resched();
        return;
    }
    m_layerOn = (value & 4) && m_blitter && m_blit;   // слой без живой ESP ПЛИС не включает
    if (!(value & 1)) {
        if (m_busyFrom) {
            m_busyClocks += g_emulation->getCurClock() - (m_busyFrom - 1);
            m_busyFrom = 0;
        }
        m_mode = m_pendReady = false;
        m_phase = 0;
        m_snapFull[0] = m_snapFull[1] = true;
    } else if (!m_mode) {
        m_mode = true;
        m_snapFull[0] = m_snapFull[1] = true;
        ready();
    } else if (value & 2)
        ready();
    resched();
}


void VectorVgaDbuf::render(uint8_t* idx)
{
    renderAny(idx, false);
}


void VectorVgaDbuf::render512(uint8_t* idx)
{
    renderAny(idx, true);
}


bool VectorVgaDbuf::shownMode512()
{
    update();
    return (m_mode && m_shown) ? m_snapM512[m_par] : (m_renderer && m_renderer->mode512());
}


void VectorVgaDbuf::renderAny(uint8_t* idx, bool w512)
{
    if (!m_ram) {
        memset(idx, 0, w512 ? 512 * 256 : 256 * 256);
        return;
    }
    update();
    bool m512 = shownMode512();
    bool snap = m_mode && m_shown;
    uint8_t scroll = snap ? m_snapScroll[m_par] : (m_renderer ? m_renderer->lineOffset() : 0xFF);
    // без режима буфера сдвиг берётся на строке 40 растра (как плата: снимок на строке), не на момент показа
    int hs = snap ? m_snapHs[m_par] : (m_renderer ? m_renderer->hscrollLatched() : m_hscroll);
    // слой блиттера: в режиме буфера -- снятый с половиной, без режима -- показываемая страница сейчас
    const uint8_t* lay = nullptr;
#ifdef VECTOR_BLIT
    if (snap) { if (m_lsnapOn[m_par]) lay = m_lsnap[m_par]; }
    else if (m_layerOn && m_blit) { BH->advance(g_emulation->getCurClock()); BH->snapshot(m_llive); lay = m_llive; }
#endif
    for (int y = 0; y < 256; y++) {
        uint8_t* row0 = idx;
        int r = (scroll - y) & 0xFF;
        const uint8_t* lr = lay ? lay + r * 192 : nullptr;
        for (int c = 0; c < 32; c++) {
            uint8_t p[4];
            for (int k = 0; k < 4; k++) {
                int a = k * 0x2000 + c * 256 + r;
                p[k] = snap ? (m_exact ? m_half : m_snap)[m_par][a] : m_ram->readByte(0x8000 + a);
                if (lr) {                        // свод по парам планов: (процессор & ~M01/M23) | P (кусок 48 байт)
                    const uint8_t* q = lr + c * 6;
                    static const int mo[4] = {0, 0, 3, 3}, po[4] = {1, 2, 4, 5};
                    p[k] = (uint8_t)((p[k] & ~q[mo[k]]) | q[po[k]]);
                }
            }
            for (int b = 7; b >= 0; b--) {
                uint8_t i4 = ((p[0] >> b) & 1) << 3 | ((p[1] >> b) & 1) << 2 | ((p[2] >> b) & 1) << 1 | ((p[3] >> b) & 1);
                if (!w512)
                    *idx++ = i4;
                else if (m512) {
                    *idx++ = i4 & 3;
                    *idx++ = i4 & 12;
                } else {
                    *idx++ = i4;
                    *idx++ = i4;
                }
            }
        }
        if (hs) {                            // горизонтальная прокрутка: точка экрана x = точка памяти x + n по кругу
            const int w = w512 ? 512 : 256, sh = (w512 ? 2 * hs : hs) % w;
            uint8_t tmp[512];
            for (int x = 0; x < w; x++)
                tmp[x] = row0[(x + sh) % w];
            memcpy(row0, tmp, w);
        }
    }
}


std::string VectorVgaDbuf::stat()
{
    update();
    char b[500];
    snprintf(b, sizeof b, "{\"present\":%d,\"mode\":%d,\"busy\":%d,\"ready\":%u,\"shown\":%u,\"readyBusy\":%u,\"violBytes\":%u,\"violFrames\":%u,\"lastRows\":%u,\"busyMs\":%.1f,\"hscroll\":%d,\"hscrollShown\":%d,\"out3b\":%u}",
             m_present, m_mode, (int)busy(), m_ready, m_shown, m_readyBusy, m_violBytes, m_violFrames, m_lastRows,
             m_busyClocks * 1000.0 / g_emulation->getFrequency(), m_hscroll,
             (m_mode && m_shown) ? (int)m_snapHs[m_par] : m_hscroll, m_out3b);
    return std::string(b) + blitStat();
}


// счётчики блиттера: дописываются к stat() как второй объект JSON
std::string VectorVgaDbuf::blitStat()
{
#ifdef VECTOR_BLIT
    if (!m_blit)
        return "";
    const blit_ctx& c = BH->ctx;
    char b[600];
    snprintf(b, sizeof b, "\n{\"blitter\":%d,\"layer\":%d,\"active\":%d,\"cmds\":%u,\"shows\":%u,\"errors\":%u,\"err\":%d,"
             "\"cacheHit\":%u,\"cacheMiss\":%u,\"mem\":%u,\"frameUs\":%u,\"frameUsMax\":%u,\"waits\":%u,\"waitUsMax\":%llu}",
             (int)m_blitter, (int)m_layerOn, (int)c.active, c.st.cmds, c.st.shows, c.st.errors, c.err, c.st.cache_hit,
             c.st.cache_miss, c.mem_used, c.st.frame_ns_last / 1000, c.st.frame_ns_max / 1000, BH->n_wait,
             (unsigned long long)(BH->wait_max * 1000000ull / BH->cpu_hz));
    return std::string(b) + "\n" + BH->stat_json();   // модель времени ESP (ред. 3.8)
#else
    return "";
#endif
}
