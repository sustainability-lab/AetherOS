#!/usr/bin/env python3
"""Generate src/aether_pinmap_esp32.h from ESP-IDF's own ESP32 headers.

Usage:  python tools/gen_esp32_pinmap.py $IDF_PATH > src/aether_pinmap_esp32.h

Sources (ESP-IDF components/soc/esp32):
  include/soc/gpio_sig_map.h        GPIO-matrix input/output signal indices
  register/soc/io_mux_reg.h         IO_MUX function names per pad
  include/soc/adc_channel.h         ADC1/ADC2 channel per GPIO
  include/soc/touch_sensor_channel.h touch pad per GPIO
  include/soc/dac_channel.h         DAC channel per GPIO
  include/soc/rtc_io_channel.h      RTC GPIO channel per GPIO
Board-level facts that are not in the headers (strapping pins, flash pins,
input-only pins, default console/JTAG) come from the ESP32 datasheet and are
listed explicitly below.
"""
import os, re, sys

NPINS = 40

def rd(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()

def friendly(sig):
    """Turn an IDF signal name into a datasheet-style label."""
    s = sig
    m = re.match(r"^U(\d)(TXD|RXD|RTS|CTS|DTR|DSR)$", s)
    if m: return f"UART{m.group(1)} {m.group(2)[:2] if m.group(2) in ('TXD','RXD') else m.group(2)}"
    spi = {"SPI": "SPI1(flash)", "HSPI": "SPI2", "VSPI": "SPI3"}
    m = re.match(r"^(SPI|HSPI|VSPI)(Q|D|CLK|HD|WP|CS\d)$", s)
    if m:
        role = {"Q": "MISO", "D": "MOSI", "CLK": "SCLK", "HD": "HD", "WP": "WP"}.get(m.group(2), m.group(2))
        return f"{spi[m.group(1)]} {role}"
    m = re.match(r"^I2CEXT(\d)_(SDA|SCL)$", s)
    if m: return f"I2C{m.group(1)} {m.group(2)}"
    m = re.match(r"^LEDC_(HS|LS)_SIG_OUT(\d+)$", s)
    if m: return f"PWM {m.group(1)} ch{m.group(2)}"
    m = re.match(r"^RMT_SIG_(OUT|IN)(\d+)$", s)
    if m: return f"RMT {'TX' if m.group(1) == 'OUT' else 'RX'}{m.group(2)}"
    m = re.match(r"^PWM(\d)_OUT(\d)([AB])$", s)
    if m: return f"MCPWM{m.group(1)} {m.group(2)}{m.group(3)}"
    m = re.match(r"^PCNT_SIG_CH(\d)_IN(\d)$", s)
    if m: return f"PCNT{m.group(2)} sig{m.group(1)}"
    m = re.match(r"^PCNT_CTRL_CH(\d)_IN(\d)$", s)
    if m: return f"PCNT{m.group(2)} ctrl{m.group(1)}"
    m = re.match(r"^I2S(\d)([IO])_(BCK|WS|DATA)_?(.*)$", s)
    if m: return f"I2S{m.group(1)} {'RX' if m.group(2) == 'I' else 'TX'} {m.group(3)}{(' ' + m.group(4)) if m.group(4) else ''}".strip()
    m = re.match(r"^EMAC_(.*)$", s)
    if m: return f"EMAC {m.group(1)}"
    m = re.match(r"^HS(\d)_(DATA\d|CLK|CMD|CD_N|WP|STROBE)$", s)
    if m: return f"SDMMC{m.group(1)} {m.group(2)}"
    m = re.match(r"^SD_(DATA\d|CLK|CMD)$", s)
    if m: return f"SD/flash {m.group(1)}"
    if s.startswith("TWAI_") or s.startswith("CAN_"): return "TWAI " + s.split("_", 1)[1]
    return s

def c_str(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"' if s is not None else "NULL"

def main():
    idf = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("IDF_PATH", "")
    soc = os.path.join(idf, "components", "soc", "esp32")
    sig = rd(os.path.join(soc, "include", "soc", "gpio_sig_map.h"))
    mux = rd(os.path.join(soc, "register", "soc", "io_mux_reg.h"))
    adc = rd(os.path.join(soc, "include", "soc", "adc_channel.h"))
    touch = rd(os.path.join(soc, "include", "soc", "touch_sensor_channel.h"))
    dac = rd(os.path.join(soc, "include", "soc", "dac_channel.h"))
    rtc = rd(os.path.join(soc, "include", "soc", "rtc_io_channel.h"))

    in_names, out_names = [None] * 256, [None] * 256
    for m in re.finditer(r"#define\s+(\w+)_IDX\s+(\d+)", sig):
        name, idx = m.group(1), int(m.group(2))
        if idx >= 256 or name.startswith(("SIG_IN_FUNC", "SIG_GPIO", "BB_DIAG")):
            continue
        # Direction: explicit suffix (_IN/_I, _OUT/_O), else implied by the name
        mm = re.match(r"^(\w+?)_(IN|I|OUT|O)$", name)
        if mm:
            base, kind = mm.group(1), ("IN" if mm.group(2) in ("IN", "I") else "OUT")
        else:
            base = name
            kind = "IN" if re.search(r"_IN\d*$|_IN\d*[A-Z]?$|RXD|_RX\d*$|SYNC|_F\d|CAP\d", name) else "OUT"
        table = in_names if kind == "IN" else out_names
        if table[idx] is None:            # first definition wins (primary name)
            table[idx] = friendly(base)

    # IO_MUX: IO_MUX_GPIOn_REG -> PERIPHS_IO_MUX_<PAD>_U, then FUNC_<PAD>_<FN> value
    pad_of = {}
    for m in re.finditer(r"#define\s+IO_MUX_GPIO(\d+)_REG\s+PERIPHS_IO_MUX_(\w+)_U", mux):
        pad_of[int(m.group(1))] = m.group(2)
    mux_fn = [[None] * 6 for _ in range(NPINS)]
    for pin, pad in pad_of.items():
        for m in re.finditer(r"#define\s+FUNC_" + re.escape(pad) + r"_(\w+)\s+(\d+)", mux):
            fn, val = m.group(1), int(m.group(2))
            if val < 6 and pin < NPINS:
                jt = {"MTDI": "JTAG TDI", "MTCK": "JTAG TCK", "MTMS": "JTAG TMS", "MTDO": "JTAG TDO"}
                mux_fn[pin][val] = "GPIO" if re.fullmatch(r"GPIO\d+(_0)?", fn) else jt.get(fn, friendly(fn))

    adc_of = {int(m.group(2)): (int(m.group(1)), int(m.group(3)))
              for m in re.finditer(r"#define\s+ADC(\d)_GPIO(\d+)_CHANNEL\s+(\d+)", adc)}
    touch_of = {int(m.group(2)): int(m.group(1))
                for m in re.finditer(r"#define\s+TOUCH_PAD_NUM(\d+)_GPIO_NUM\s+(\d+)", touch)}
    dac_of = {int(m.group(2)): int(m.group(1)) + 1
              for m in re.finditer(r"#define\s+DAC_CHAN(\d)_GPIO_NUM\s+(\d+)", dac)}
    rtc_of = {int(m.group(1)): int(m.group(2))
              for m in re.finditer(r"#define\s+RTCIO_GPIO(\d+)_CHANNEL\s+(\d+)", rtc)}

    # Datasheet facts (ESP32 Series Datasheet, "Pin Definitions" / "Strapping Pins")
    exists = set(list(range(0, 20)) + [21, 22, 23, 25, 26, 27] + list(range(32, 40)))
    input_only = set(range(34, 40))
    strapping = {0: "strapping: boot mode", 2: "strapping: boot mode", 5: "strapping: SDIO timing",
                 12: "strapping: flash voltage (MTDI)", 15: "strapping: boot log (MTDO)"}
    flash = set(range(6, 12))
    jtag = {12: "JTAG TDI", 13: "JTAG TCK", 14: "JTAG TMS", 15: "JTAG TDO"}
    console = {1: "UART0 TX (console)", 3: "UART0 RX (console)"}

    out = []
    w = out.append
    w("// AUTO-GENERATED by tools/gen_esp32_pinmap.py from ESP-IDF soc/esp32 headers.")
    w("// Do not edit by hand; regenerate after an ESP-IDF upgrade.")
    w("#ifndef AETHER_PINMAP_ESP32_H")
    w("#define AETHER_PINMAP_ESP32_H")
    w("")
    w("#define AE_ESP32_NPINS 40")
    w("")
    w("// Per-pin static facts: caps bitmask, ADC unit/channel, touch pad, DAC, RTC GPIO, note")
    w("static const ae_pin_static_t AE_ESP32_PINS[AE_ESP32_NPINS] = {")
    for p in range(NPINS):
        if p not in exists:
            w(f"    {{ {p}, NULL, 0, -1, -1, -1, -1, -1, NULL }},")
            continue
        caps = ["AE_CAP_IN"]
        if p not in input_only: caps += ["AE_CAP_OUT", "AE_CAP_PULL", "AE_CAP_PWM"]
        else: caps += ["AE_CAP_INPUT_ONLY"]
        a = adc_of.get(p)
        if a: caps.append("AE_CAP_ADC")
        if p in touch_of: caps.append("AE_CAP_TOUCH")
        if p in dac_of: caps.append("AE_CAP_DAC")
        if p in rtc_of: caps.append("AE_CAP_RTC")
        if p in strapping: caps.append("AE_CAP_STRAP")
        if p in flash: caps.append("AE_CAP_FLASH")
        if p in jtag: caps.append("AE_CAP_JTAG")
        if p in console: caps.append("AE_CAP_CONSOLE")
        notes = []
        if p in flash: notes.append("connected to SPI flash; do not use")
        if p in strapping: notes.append(strapping[p])
        if p in input_only: notes.append("input only, no internal pulls")
        if a and a[0] == 2: notes.append("ADC2 unavailable while Wi-Fi is on")
        if p in console: notes.append(console[p])
        if p in jtag: notes.append(jtag[p])
        if p in (16, 17): notes.append("used by PSRAM on WROVER modules")
        w(f"    {{ {p}, \"GPIO{p}\", {' | '.join(caps)}, {a[0] if a else -1}, {a[1] if a else -1}, "
          f"{touch_of.get(p, -1)}, {dac_of.get(p, -1)}, {rtc_of.get(p, -1)}, {c_str('; '.join(notes) or None)} }},")
    w("};")
    w("")
    w("// IO_MUX function names per pin (index = MCU_SEL / fun_sel value)")
    w("static const char* const AE_ESP32_IOMUX_FN[AE_ESP32_NPINS][6] = {")
    for p in range(NPINS):
        w("    { " + ", ".join(c_str(x) for x in mux_fn[p]) + " },")
    w("};")
    w("")
    for label, arr in (("AE_ESP32_IN_SIG", in_names), ("AE_ESP32_OUT_SIG", out_names)):
        w(f"// GPIO-matrix {'input' if 'IN' in label else 'output'} signal names (index = signal number)")
        w(f"static const char* const {label}[256] = {{")
        for i in range(0, 256, 4):
            w("    " + ", ".join(c_str(x) for x in arr[i:i + 4]) + ",")
        w("};")
        w("")
    w("#endif // AETHER_PINMAP_ESP32_H")
    print("\n".join(out))

if __name__ == "__main__":
    main()
