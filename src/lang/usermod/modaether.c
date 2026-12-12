// `import aether`: AetherOS hardware access from Python, through the same
// bindings the Aether interpreter uses (GPIO via the HAL/port, pin blueprint
// registry, guarded MMIO). Every call is safe on every target.
#include "py/runtime.h"
#include "py/obj.h"
#include "../aether_lang.h"

static mp_obj_t mod_gpio_mode(mp_obj_t pin, mp_obj_t mode) {
    if (!ae_bind_gpio_mode(mp_obj_get_int(pin), mp_obj_get_int(mode)))
        mp_raise_ValueError(MP_ERROR_TEXT("pin not available"));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_gpio_mode_obj, mod_gpio_mode);

static mp_obj_t mod_gpio_write(mp_obj_t pin, mp_obj_t level) {
    if (!ae_bind_gpio_write(mp_obj_get_int(pin), mp_obj_is_true(level)))
        mp_raise_ValueError(MP_ERROR_TEXT("pin not available"));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_gpio_write_obj, mod_gpio_write);

static mp_obj_t mod_gpio_read(mp_obj_t pin) {
    return mp_obj_new_int(ae_bind_gpio_read(mp_obj_get_int(pin)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_gpio_read_obj, mod_gpio_read);

static mp_obj_t mod_pin_label(mp_obj_t pin, mp_obj_t label) {
    ae_bind_pin_label(mp_obj_get_int(pin), mp_obj_str_get_str(label));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_pin_label_obj, mod_pin_label);

static mp_obj_t mod_pin(mp_obj_t pin) {
    char buf[200];
    ae_bind_pin_text(mp_obj_get_int(pin), buf, sizeof(buf));
    return mp_obj_new_str(buf, strlen(buf));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_pin_obj, mod_pin);

static mp_obj_t mod_chip(void) {
    char buf[200];
    ae_bind_chip_text(buf, sizeof(buf));
    return mp_obj_new_str(buf, strlen(buf));
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_chip_obj, mod_chip);

static mp_obj_t mod_pins(void) {
    ae_bind_pins_print();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_pins_obj, mod_pins);

static mp_obj_t mod_mmio_write(mp_obj_t addr, mp_obj_t val) {
    if (!ae_bind_mmio_write((uint32_t)mp_obj_get_int_truncated(addr), (uint32_t)mp_obj_get_int_truncated(val)))
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("protected address"));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_mmio_write_obj, mod_mmio_write);

static mp_obj_t mod_mmio_read(mp_obj_t addr) {
    uint32_t v = 0;
    if (!ae_bind_mmio_read((uint32_t)mp_obj_get_int_truncated(addr), &v))
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("protected address"));
    return mp_obj_new_int_from_uint(v);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_mmio_read_obj, mod_mmio_read);

static mp_obj_t mod_ticks_ms(void) { return mp_obj_new_int_from_ull(ae_bind_time_us() / 1000u); }
static MP_DEFINE_CONST_FUN_OBJ_0(mod_ticks_ms_obj, mod_ticks_ms);
static mp_obj_t mod_ticks_us(void) { return mp_obj_new_int_from_ull(ae_bind_time_us()); }
static MP_DEFINE_CONST_FUN_OBJ_0(mod_ticks_us_obj, mod_ticks_us);

static mp_obj_t mod_sleep_ms(mp_obj_t ms) {
    ae_bind_sleep_ms(mp_obj_get_int(ms));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sleep_ms_obj, mod_sleep_ms);

static const mp_rom_map_elem_t aether_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_aether) },
    { MP_ROM_QSTR(MP_QSTR_gpio_mode), MP_ROM_PTR(&mod_gpio_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_gpio_write), MP_ROM_PTR(&mod_gpio_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_gpio_read), MP_ROM_PTR(&mod_gpio_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_pin_label), MP_ROM_PTR(&mod_pin_label_obj) },
    { MP_ROM_QSTR(MP_QSTR_pin), MP_ROM_PTR(&mod_pin_obj) },
    { MP_ROM_QSTR(MP_QSTR_pins), MP_ROM_PTR(&mod_pins_obj) },
    { MP_ROM_QSTR(MP_QSTR_chip), MP_ROM_PTR(&mod_chip_obj) },
    { MP_ROM_QSTR(MP_QSTR_mmio_write), MP_ROM_PTR(&mod_mmio_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_mmio_read), MP_ROM_PTR(&mod_mmio_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_ticks_ms), MP_ROM_PTR(&mod_ticks_ms_obj) },
    { MP_ROM_QSTR(MP_QSTR_ticks_us), MP_ROM_PTR(&mod_ticks_us_obj) },
    { MP_ROM_QSTR(MP_QSTR_sleep_ms), MP_ROM_PTR(&mod_sleep_ms_obj) },
    { MP_ROM_QSTR(MP_QSTR_IN), MP_ROM_INT(0) },
    { MP_ROM_QSTR(MP_QSTR_OUT), MP_ROM_INT(1) },
    { MP_ROM_QSTR(MP_QSTR_IN_PULLUP), MP_ROM_INT(2) },
    { MP_ROM_QSTR(MP_QSTR_IN_PULLDOWN), MP_ROM_INT(3) },
    { MP_ROM_QSTR(MP_QSTR_OUT_OD), MP_ROM_INT(4) },
};
static MP_DEFINE_CONST_DICT(aether_globals, aether_globals_table);
const mp_obj_module_t aether_user_cmodule = { .base = { &mp_type_module }, .globals = (mp_obj_dict_t*)&aether_globals };
MP_REGISTER_MODULE(MP_QSTR_aether, aether_user_cmodule);
