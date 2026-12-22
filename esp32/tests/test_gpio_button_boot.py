# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""A GPIO key held at power-on never starts a turn: button_init reads the real pin, and the
held key's release is swallowed (no orphan release for a gesture to read)."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / 'components/muse/muse_board.c'

HARNESS = r'''
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

typedef int gpio_num_t;
typedef int esp_err_t;
#define ESP_OK 0
typedef struct { uint64_t pin_bit_mask; int mode; int pull_up_en; int pull_down_en; int intr_type; } gpio_config_t;
#define GPIO_MODE_INPUT 1
#define GPIO_PULLUP_ENABLE 1
#define GPIO_PULLUP_DISABLE 0
#define GPIO_IS_VALID_OUTPUT_GPIO(g) ((g) < 32)
static int levels[40] = { [0 ... 39] = 1 };   /* high = released on the active-low keys */
static int gpio_get_level(gpio_num_t g) { return levels[g]; }
static esp_err_t gpio_config(const gpio_config_t *io) { (void)io; return ESP_OK; }
static esp_err_t gpio_isr_handler_add(gpio_num_t g, void (*h)(void *), void *arg) { (void)g; (void)h; (void)arg; return ESP_OK; }
static esp_err_t gpio_intr_disable(gpio_num_t g) { (void)g; return ESP_OK; }
static esp_err_t muse_gpio_isr_service(void) { return ESP_OK; }
static void on_button_line(void *arg) { (void)arg; }
#define ESP_RETURN_ON_ERROR(x, tag, ...) do { esp_err_t e_ = (x); if (e_ != ESP_OK) return e_; } while (0)
#define TAG "board"
#define ESP_LOGW(...) do {} while (0)
#define ESP_LOGI(...) do {} while (0)

typedef struct {
    gpio_num_t gpio;
    bool active_high;
    bool pressed;
    bool held_at_init;
    uint8_t stable;
    uint32_t up_seq;
} muse_gpio_button_t;
#define DEBOUNCE_SAMPLES 3
#define DEBOUNCE_POLL_MS 10
#define MUSE_BTN_TALK_PRESS 1u
#define MUSE_BTN_TALK_RELEASE 2u
static uint32_t seq;
static uint32_t muse_link_prompt_seq(void) { return seq++; }
static bool asleep;
static bool muse_state_asleep(void) { return asleep; }
static int press_up_seen;
static void muse_input_press_seen_up(uint32_t s) { (void)s; press_up_seen++; }

@CODE@

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void)
{
    /* A: the key held at power-on (active low): no press at boot, no release event on letting go,
     * and a normal press after that works. */
    muse_gpio_button_t a;
    levels[5] = 0;
    CHECK(muse_gpio_button_init(&a, 5) == ESP_OK);
    CHECK(a.pressed && a.held_at_init);
    unsigned ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&a);
    CHECK(ev == 0);
    levels[5] = 1;   /* released */
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&a);
    CHECK(ev == 0);   /* swallowed: no orphan release */
    CHECK(!a.pressed && !a.held_at_init);
    levels[5] = 0;   /* a real press */
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&a);
    CHECK(ev == MUSE_BTN_TALK_PRESS);
    levels[5] = 1;
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&a);
    CHECK(ev == MUSE_BTN_TALK_RELEASE);

    /* B: low at init but released before the first poll: the first legitimate press isn't lost. */
    muse_gpio_button_t b;
    levels[6] = 0;
    CHECK(muse_gpio_button_init(&b, 6) == ESP_OK);
    levels[6] = 1;
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&b);
    CHECK(ev == 0);
    levels[6] = 0;
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&b);
    CHECK(ev == MUSE_BTN_TALK_PRESS);

    /* C: released at init: nothing stale, a press works at once. */
    muse_gpio_button_t c;
    levels[7] = 1;
    CHECK(muse_gpio_button_init(&c, 7) == ESP_OK);
    CHECK(!c.pressed && !c.held_at_init);
    levels[7] = 0;
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&c);
    CHECK(ev == MUSE_BTN_TALK_PRESS);

    /* D: an active-high key held at power-on: same rule. */
    muse_gpio_button_t d;
    levels[8] = 1;
    CHECK(muse_gpio_button_init_high(&d, 8) == ESP_OK);
    CHECK(d.pressed && d.held_at_init);
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&d);
    CHECK(ev == 0);
    levels[8] = 0;   /* released */
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&d);
    CHECK(ev == 0);
    levels[8] = 1;   /* a real press */
    ev = 0;
    for (int i = 0; i < 6; i++) ev |= muse_gpio_button_poll(&d);
    CHECK(ev == MUSE_BTN_TALK_PRESS);

    printf("fails %d\n", fails);
    return fails != 0;
}
'''


def function(source, signature):
    start = source.index(signature)
    return source[start:source.index('\n}\n', start) + 3]


class GpioButtonBootPress(unittest.TestCase):
    def test_a_key_held_at_boot_is_ignored_until_release(self):
        cc = shlex.split(os.environ.get('CC', 'cc'))
        if not shutil.which(cc[0]):
            self.skipTest(f'no C compiler ({cc[0]})')
        source = BOARD.read_text()
        code = (function(source, 'static esp_err_t button_init(') +
                function(source, 'esp_err_t muse_gpio_button_init(muse_gpio_button_t *b, gpio_num_t gpio)\n{') +
                function(source, 'esp_err_t muse_gpio_button_init_high(') +
                function(source, 'static bool raw_pressed(') +
                function(source, 'unsigned muse_gpio_button_poll('))
        with tempfile.TemporaryDirectory() as directory:
            d = Path(directory)
            (d / 'harness.c').write_text(HARNESS.replace('@CODE@', code))
            build = subprocess.run([*cc, '-std=gnu11', '-Wall', '-Wno-unused-function',
                                    str(d / 'harness.c'), '-o', str(d / 'harness')],
                                   capture_output=True, text=True)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            run = subprocess.run([str(d / 'harness')], capture_output=True, text=True)
            self.assertEqual(run.stdout.strip().split('\n')[-1], 'fails 0', run.stdout + run.stderr)
            self.assertEqual(run.returncode, 0, run.stdout)


if __name__ == '__main__':
    unittest.main()
