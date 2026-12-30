// license:BSD-3-Clause
// copyright-holders:keroism

/*
    Handhelds with a GeneralPlus GPCE36xx / GPCE5xx series SoC


    Bitzee Doghouse (Spin Master, T.22909)

    - GPCE500A
    - XM25QH64C 8MB SPI flash, holds the program and all of the data
    - 1.77" 128x160 colour LCD with an ST7735 type controller on SPI2, lit by
      four white LEDs
    - PAN1026 2.4GHz radio on the SPI2 clock pin, driven in software
    - push button, two touch sensitive switches wired in parallel, and a spring
      switch that closes when the unit is shaken or tilted
    - speaker, 3 AAA batteries

    The LCD is drawn at 21x26, as blocks of 6x6 pixels.

    IOA3   out  LCD power, active low
    IOA5   out  LCD data / command
    IOA6   out  LCD reset, active low
    IOA7   in   battery voltage through a 510k/430k divider
    IOA8   in   push button
    IOA9   in   touch switches
    IOA11  out  LCD backlight
    IOA14  out  low side of the battery voltage divider
    IOB0   out  radio chip select, active low
    IOB10  in   LCD tearing effect
    IOB11  in   shake switch
    IOB12  out  LCD chip select, active low
    IOB13  out  LCD and radio clock
    IOB14  i/o  radio data
    IOB15  out  LCD data
    IOC1   in   debugger clock and reset, high
    IOC2-7      SPI flash

    The pet is saved in one of the security registers of the flash, not in the
    main array, so it isn't part of the dump.

    Asleep, the unit only reacts to the button, which has to be held for about
    two seconds.

    The radio is used to visit the pet of another unit, by going to the park with
    both of them. To try that with two instances of MAME, set them up as
    described in machine/radio_link.cpp and give each its own nvram_directory.


    Bitzee Wizarding World Harry Potter (Spin Master)

    - GPCE500A
    - XM25QH64D 8MB SPI flash, holds the program and all of the data
    - a line of 24 RGB LEDs on a strip of flexible PCB, which a coil flaps up and
      down 20 times a second to draw a picture of 24 lines in the air
    - three N55P243 LED drivers on SPI2, for eight LEDs each
    - SC7A20H accelerometer on SPI2; the program also supports other ones
    - three touch pads in front of the display, which also sense a finger swiped
      across them, and one on the flapping strip
    - switch that closes while the box is open
    - speaker, 3 AAA batteries

    The connections are from the FCC schematics of Bitzee Jurassic World (22910),
    which is the same hardware with a PAN1026 radio added. The program of this
    toy uses them in the same way.

    IOA0-1  out  coil, one for each direction
    IOA4    in   touch pad on the strip
    IOA5-7  in   left, middle and right touch pad
    IOA8    in   temperature, a 10K NTC thermistor against a 10K resistor
    IOA9    in   battery voltage through a 510k/430k divider
    IOA10   out  low side of the battery voltage divider
    IOA14   out  coil and LED supplies
    IOB3    in   box switch, high while open
    IOB9    out  accelerometer chip select, active low
    IOB12   out  LED driver chip select, active low
    IOB13   out  LED driver and accelerometer clock
    IOB14   in   LED driver and accelerometer data
    IOB15   out  LED driver and accelerometer data
    IOC1    in   debugger clock and reset, high
    IOC2-7       SPI flash

    Asleep, the unit only reacts to the box being opened.

    A new unit runs a demo that switches itself off when it is over. Swiping
    across the pads while it runs starts the game.
*/

#include "emu.h"

#include "machine/generalplus_gpce5_soc.h"
#include "machine/generic_spi_flash.h"
#include "machine/lis3dh.h"
#include "machine/pan1026.h"
#include "machine/radio_link.h"
#include "video/n55p243.h"
#include "video/st7735_lcdc.h"

#include "screen.h"
#include "speaker.h"

#include <algorithm>
#include <cmath>


namespace {

class bitzee_doghouse_state : public driver_device
{
public:
	bitzee_doghouse_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_spiflash(*this, "spiflash"),
		m_lcdc(*this, "lcdc"),
		m_radio(*this, "radio"),
		m_radio_link(*this, "radio_link"),
		m_spirom(*this, "spi")
	{ }

	void bitzeedh(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	void porta_w(offs_t offset, u16 data, u16 mem_mask);
	void portb_w(offs_t offset, u16 data, u16 mem_mask);
	void spi2_w(u8 data);
	u16 battery_r();

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	required_device<generalplus_gpce5_device> m_maincpu;
	required_device<generic_spi_flash_device> m_spiflash;
	required_device<st7735_lcdc_device> m_lcdc;
	required_device<pan1026_device> m_radio;
	required_device<radio_link_device> m_radio_link;
	required_memory_region m_spirom;

	u8 m_lcd_power = 0;
	u8 m_lcd_backlight = 0;
	u8 m_lcd_rs = 0;
	u8 m_lcd_cs = 1;
	u8 m_battery_measure = 0;
};


class bitzee_flap_state : public driver_device
{
public:
	bitzee_flap_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_spiflash(*this, "spiflash"),
		m_leds(*this, "leds%u", 1U),
		m_accel(*this, "accel"),
		m_pads(*this, "PADS"),
		m_motion(*this, "MOTION"),
		m_spirom(*this, "spi")
	{ }

	void bitzeehp(machine_config &config) ATTR_COLD;

	DECLARE_INPUT_CHANGED_MEMBER(pads_changed) { update_pads(); }
	DECLARE_INPUT_CHANGED_MEMBER(swipe_changed);
	DECLARE_INPUT_CHANGED_MEMBER(box_changed);

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	static constexpr int WIDTH = 24;        // LEDs
	static constexpr int HEIGHT = 24;       // lines
	static constexpr int PIXEL = 8;         // size of an LED on the screen

	void porta_w(offs_t offset, u16 data, u16 mem_mask);
	void portb_w(offs_t offset, u16 data, u16 mem_mask);
	void spi2_w(u8 data);
	u8 spi2_r();
	u16 battery_r();
	template <int Axis> u16 accel_r();

	void update_pads();
	TIMER_CALLBACK_MEMBER(swipe_step);

	void coil_w(u16 data);
	void led_enable_w(int state);
	template <unsigned Chip> void led_w(offs_t offset, u8 data);
	int current_line() const;
	void draw_led(unsigned led, int line);

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	required_device<generalplus_gpce5_device> m_maincpu;
	required_device<generic_spi_flash_device> m_spiflash;
	required_device_array<n55p243_device, 3> m_leds;
	required_device<sc7a20h_device> m_accel;
	required_ioport m_pads;
	required_ioport m_motion;
	required_memory_region m_spirom;

	emu_timer *m_swipe_timer = nullptr;
	u8 m_swipe_pads = 0;        // pads touched by a swipe under way
	u8 m_swipe_right = 0;
	u8 m_box_open = 1;

	bitmap_rgb32 m_picture[2];  // being drawn, and the last one completed
	int m_shift[2] = { };       // how far up they are, in pixels of the screen
	attotime m_swing_start;
	attotime m_picture_start;
	u8 m_led[WIDTH][3] = { };
	int m_drawn[WIDTH] = { };   // lines drawn by each LED
	u8 m_coil = 0;
	u8 m_led_cs = 1;
	u8 m_accel_cs = 1;
	u8 m_supply = 0;
	u8 m_battery_measure = 0;
};


static INPUT_PORTS_START( bitzeedh )
	PORT_START("BUTTONS")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Button") PORT_WRITE_LINE_DEVICE_MEMBER("maincpu", FUNC(generalplus_gpce5_device::porta_w<8>))
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_NAME("Touch") PORT_WRITE_LINE_DEVICE_MEMBER("maincpu", FUNC(generalplus_gpce5_device::porta_w<9>))
	PORT_BIT( 0x04, IP_ACTIVE_HIGH, IPT_BUTTON3 ) PORT_NAME("Shake") PORT_WRITE_LINE_DEVICE_MEMBER("maincpu", FUNC(generalplus_gpce5_device::portb_w<11>))
INPUT_PORTS_END

static INPUT_PORTS_START( bitzeehp )
	PORT_START("PADS")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Left") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bitzee_flap_state::pads_changed), 0)
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_NAME("Middle") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bitzee_flap_state::pads_changed), 0)
	PORT_BIT( 0x04, IP_ACTIVE_HIGH, IPT_BUTTON3 ) PORT_NAME("Right") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bitzee_flap_state::pads_changed), 0)

	PORT_START("BUTTONS")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON4 ) PORT_NAME("Touch Display") PORT_WRITE_LINE_DEVICE_MEMBER("maincpu", FUNC(generalplus_gpce5_device::porta_touch_w<4>))
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_BUTTON5 ) PORT_NAME("Swipe Left") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bitzee_flap_state::swipe_changed), 0)
	PORT_BIT( 0x04, IP_ACTIVE_HIGH, IPT_BUTTON6 ) PORT_NAME("Swipe Right") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bitzee_flap_state::swipe_changed), 1)
	PORT_BIT( 0x08, IP_ACTIVE_HIGH, IPT_BUTTON9 ) PORT_NAME("Close / Open Box") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bitzee_flap_state::box_changed), 0)

	PORT_START("MOTION")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT ) PORT_NAME("Tilt Left")
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT ) PORT_NAME("Tilt Right")
	PORT_BIT( 0x04, IP_ACTIVE_HIGH, IPT_JOYSTICK_UP ) PORT_NAME("Tilt Up")
	PORT_BIT( 0x08, IP_ACTIVE_HIGH, IPT_JOYSTICK_DOWN ) PORT_NAME("Tilt Down")
	PORT_BIT( 0x10, IP_ACTIVE_HIGH, IPT_BUTTON7 ) PORT_NAME("Shake")
	PORT_BIT( 0x20, IP_ACTIVE_HIGH, IPT_BUTTON8 ) PORT_NAME("Toss")
INPUT_PORTS_END


void bitzee_doghouse_state::machine_start()
{
	m_spiflash->set_rom_ptr(m_spirom->base());
	m_spiflash->set_rom_size(m_spirom->bytes());

	m_maincpu->portc_w<1>(1);

	save_item(NAME(m_lcd_power));
	save_item(NAME(m_lcd_backlight));
	save_item(NAME(m_lcd_rs));
	save_item(NAME(m_lcd_cs));
	save_item(NAME(m_battery_measure));
}

void bitzee_doghouse_state::porta_w(offs_t offset, u16 data, u16 mem_mask)
{
	// the LCD supply is held off by a pull-up, and nothing lights the
	// backlight, while their pins aren't driven
	m_lcd_power = BIT(~data & mem_mask, 3);
	m_lcd_backlight = BIT(data, 11);
	m_lcd_rs = BIT(data, 5);
	m_battery_measure = BIT(~data & mem_mask, 14);

	// Switching the supply off doesn't reset the controller by itself: the
	// demo turns the LCD off when it ends and just turns it back on for the
	// next run, without setting it up again. The lines to it are left high, so
	// they may well keep it powered.
	m_lcdc->reset_w(BIT(data, 6));
}

void bitzee_doghouse_state::portb_w(offs_t offset, u16 data, u16 mem_mask)
{
	m_lcd_cs = BIT(data | ~mem_mask, 12);

	m_radio->csn_w(BIT(data | ~mem_mask, 0));
	m_radio->data_w(BIT(data, 14));
	m_radio->sck_w(BIT(data, 13));
}

void bitzee_doghouse_state::spi2_w(u8 data)
{
	if (m_lcd_cs)
		return;

	if (m_lcd_rs)
		m_lcdc->lcdc_data_w(data);
	else
		m_lcdc->lcdc_command_w(data);
}

// three fresh AAA batteries, in millivolts after the divider; without its low
// side the divider just pulls the pin up
u16 bitzee_doghouse_state::battery_r()
{
	return m_battery_measure ? 2060 : 3300;
}

u32 bitzee_doghouse_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (!m_lcd_power || !m_lcd_backlight)
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	return m_lcdc->render_to_bitmap(screen, bitmap, cliprect);
}

void bitzee_doghouse_state::bitzeedh(machine_config &config)
{
	GPCE5(config, m_maincpu, 81'920'000, "spi"); // internal oscillator
	m_maincpu->add_route(ALL_OUTPUTS, "speaker", 1.0);
	m_maincpu->port_out<0>().set(FUNC(bitzee_doghouse_state::porta_w));
	m_maincpu->port_out<1>().set(FUNC(bitzee_doghouse_state::portb_w));
	m_maincpu->spi1_cs().set([this] (int state) { if (state) m_spiflash->set_ready(); });
	m_maincpu->spi1_tx().set(m_spiflash, FUNC(generic_spi_flash_device::write));
	m_maincpu->spi1_rx().set(m_spiflash, FUNC(generic_spi_flash_device::read));
	m_maincpu->spi2_tx().set(FUNC(bitzee_doghouse_state::spi2_w));
	m_maincpu->adc_in<4>().set(FUNC(bitzee_doghouse_state::battery_r));

	GENERIC_SPI_FLASH(config, m_spiflash);
	m_spiflash->set_jedec_manufacturer(0x20);
	m_spiflash->set_jedec_memtype(0x40);
	m_spiflash->set_jedec_capacity(0x17);
	m_spiflash->set_device_id(0x16);
	m_spiflash->set_security_registers(3);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	// Lines take (5 * 2 + 40) cycles of the LCD's 850kHz oscillator, with 60 + 2
	// of them before and 60 after the picture, as set through FRMCTR1. The pixel
	// clock isn't a real one, it only gives these lines a width.
	screen.set_raw(850'000 * 3, 150, 0, 128, 60 + 160 + 62, 0, 160);
	screen.set_screen_update(FUNC(bitzee_doghouse_state::screen_update));
	screen.screen_vblank().set(m_maincpu, FUNC(generalplus_gpce5_device::portb_w<10>));

	ST7735(config, m_lcdc, 0);
	m_lcdc->set_rotate_portrait(false);

	PAN1026(config, m_radio, 16_MHz_XTAL);
	m_radio->data_cb().set(m_maincpu, FUNC(generalplus_gpce5_device::portb_w<14>));
	m_radio->set_air_callback(m_radio_link, FUNC(radio_link_device::send));

	RADIO_LINK(config, m_radio_link);
	m_radio_link->set_receive_callback(m_radio, FUNC(pan1026_device::air_w));

	SPEAKER(config, "speaker").front_center();
}


void bitzee_flap_state::machine_start()
{
	m_spiflash->set_rom_ptr(m_spirom->base());
	m_spiflash->set_rom_size(m_spirom->bytes());

	m_maincpu->portc_w<1>(1);
	m_maincpu->portb_w<3>(1);

	m_swipe_timer = timer_alloc(FUNC(bitzee_flap_state::swipe_step), this);

	for (bitmap_rgb32 &picture : m_picture)
	{
		picture.allocate(WIDTH, HEIGHT);
		picture.fill(rgb_t::black());
	}

	save_item(NAME(m_swipe_pads));
	save_item(NAME(m_swipe_right));
	save_item(NAME(m_box_open));
	save_item(NAME(m_picture[0]));
	save_item(NAME(m_picture[1]));
	save_item(NAME(m_shift));
	save_item(NAME(m_swing_start));
	save_item(NAME(m_picture_start));
	save_item(NAME(m_led));
	save_item(NAME(m_drawn));
	save_item(NAME(m_coil));
	save_item(NAME(m_led_cs));
	save_item(NAME(m_accel_cs));
	save_item(NAME(m_supply));
	save_item(NAME(m_battery_measure));
}

void bitzee_flap_state::porta_w(offs_t offset, u16 data, u16 mem_mask)
{
	m_supply = BIT(data, 14);
	m_battery_measure = BIT(~data & mem_mask, 10);
}

void bitzee_flap_state::portb_w(offs_t offset, u16 data, u16 mem_mask)
{
	u8 const led_cs = BIT(data | ~mem_mask, 12);
	if (led_cs != m_led_cs)
	{
		m_led_cs = led_cs;
		for (auto &leds : m_leds)
			leds->cs_w(led_cs);
	}

	u8 const accel_cs = BIT(data | ~mem_mask, 9);
	if (accel_cs != m_accel_cs)
	{
		m_accel_cs = accel_cs;
		m_accel->spi_cs_w(accel_cs);
	}
}

void bitzee_flap_state::spi2_w(u8 data)
{
	if (!m_led_cs)
	{
		for (auto &leds : m_leds)
			leds->write(data);
	}
	if (!m_accel_cs)
		m_accel->spi_w(data);
}

u8 bitzee_flap_state::spi2_r()
{
	u8 data = 0xff;
	if (!m_led_cs)
	{
		for (auto &leds : m_leds)
			data &= leds->read();
	}
	if (!m_accel_cs)
		data &= m_accel->spi_r();
	return data;
}

// three fresh AAA batteries, in millivolts after the divider; without its low
// side the divider just pulls the pin up
u16 bitzee_flap_state::battery_r()
{
	return m_battery_measure ? 2060 : 3300;
}

void bitzee_flap_state::update_pads()
{
	u8 const pads = m_pads->read() | m_swipe_pads;
	m_maincpu->porta_touch_w<5>(BIT(pads, 0));
	m_maincpu->porta_touch_w<6>(BIT(pads, 1));
	m_maincpu->porta_touch_w<7>(BIT(pads, 2));
}

INPUT_CHANGED_MEMBER(bitzee_flap_state::swipe_changed)
{
	if (newval)
	{
		m_swipe_right = param;
		m_swipe_timer->adjust(attotime::zero, 0);
	}
}

INPUT_CHANGED_MEMBER(bitzee_flap_state::box_changed)
{
	if (newval)
	{
		m_box_open ^= 1;
		m_maincpu->portb_w<3>(m_box_open);
	}
}

// A finger is on each pad for 100ms, and reaches the next one after 50ms. The
// program looks at the pads every 50ms, and gives a swipe 300ms to complete.
TIMER_CALLBACK_MEMBER(bitzee_flap_state::swipe_step)
{
	m_swipe_pads = 0;
	for (int i = 0; i < 3; i++)
	{
		if ((param == i) || (param == i + 1))
			m_swipe_pads |= 1 << (m_swipe_right ? i : (2 - i));
	}
	update_pads();

	if (m_swipe_pads)
		m_swipe_timer->adjust(attotime::from_msec(50), param + 1);
}

// Acceleration in milli-g, 1000 along Z with the toy lying on a table. The program
// wants to see about 60 to 80 degrees when it is stood up, and 25 to 90 for the
// other directions. Thrown up, it is weightless until it is caught, but not down to
// zero: the program ignores a sample with nothing on any axis.
template <int Axis>
u16 bitzee_flap_state::accel_r()
{
	constexpr double TILT = 70.0 * M_PI / 180.0;

	u8 const motion = m_motion->read();
	if (BIT(motion, 5))
		return (Axis == 2) ? 50 : 0;

	int const side = BIT(motion, 1) - BIT(motion, 0);
	int const front = BIT(motion, 2) - BIT(motion, 3);
	double const tilted = std::hypot(side, front);

	double mg;
	switch (Axis)
	{
	case 0:  mg = tilted ? (1000.0 * sin(TILT) * front / tilted) : 0.0; break;
	case 1:  mg = tilted ? (1000.0 * sin(TILT) * side / tilted) : 0.0; break;
	default: mg = tilted ? (1000.0 * cos(TILT)) : 1000.0; break;
	}

	if (BIT(motion, 4))
		mg += ((Axis == 1) ? 1500.0 : 600.0) * sin(2.0 * M_PI * 6.0 * machine().time().as_double() + Axis);

	return u16(s16(std::lround(mg)));
}


// The coil pulls the strip down for 25ms and up for 25ms. The picture is drawn on
// the way up, from the bottom line. As the strip lags behind the coil that may
// already start before the coil reverses, so a swing is counted from the
// beginning of the way down here.

void bitzee_flap_state::coil_w(u16 data)
{
	u8 const coil = data ? 1 : 0;
	if (coil == m_coil)
		return;

	m_coil = coil;
	if (!coil)
		return;

	copybitmap(m_picture[1], m_picture[0], 0, 0, 0, 0, m_picture[0].cliprect());
	m_shift[1] = m_shift[0];
	m_picture[0].fill(rgb_t::black());
	m_swing_start = machine().time();
}

// The LEDs are switched on for the first line and off after the last one. The
// player can set the picture higher or lower to make up for the differences
// between strips; the program starts it later or earlier then, in steps of 195us.
// The strip moves up by about a quarter of a line in that time.
void bitzee_flap_state::led_enable_w(int state)
{
	if (!state)
		return;

	static constexpr int DEFAULT_START = 25'250; // microseconds
	static constexpr int STEP = 195;

	int const start = int((machine().time() - m_swing_start).as_ticks(1'000'000));
	m_shift[0] = int(std::lround(double(start - DEFAULT_START) / STEP)) * PIXEL / 4;
	m_picture_start = machine().time();
	std::fill(std::begin(m_drawn), std::end(m_drawn), 0);
}

// The strip doesn't move at an even speed. The program has a table of how long
// to show each line to space them evenly, in units of a 16th of the CPU clock,
// and takes another 146us or so to set up the LEDs for the next one. That varies
// with the picture, and the LEDs don't all change at once either. It would only
// show as ragged lines, so the nearest whole line is taken.
int bitzee_flap_state::current_line() const
{
	static constexpr int SETUP = 746;
	static constexpr int TIMES[HEIGHT] =
	{
		4304, 4106, 3908, 3710, 3512, 3314, 3116, 2918,
		2720, 2522, 2324, 3124, 2922, 3020, 3118, 2816,
		3014, 2812, 3010, 3108, 4256, 4554, 6652, 7652
	};

	int time = int((machine().time() - m_picture_start).as_ticks(81'920'000 / 16));
	int line = 0;
	while ((line < HEIGHT) && (time >= (TIMES[line] + SETUP) / 2))
	{
		time -= TIMES[line] + SETUP;
		line++;
	}
	return line;
}

// An LED leaves a trail of its colour behind until it changes.
void bitzee_flap_state::draw_led(unsigned led, int line)
{
	if (line <= m_drawn[led])
		return;

	// the program sets the LEDs up to a quarter of what the drivers can do
	u8 colour[3];
	for (unsigned i = 0; i < 3; i++)
		colour[i] = u8(std::lround(255.0 * std::pow(std::min(m_led[led][i] / 63.0, 1.0), 1.0 / 2.2)));

	for (int i = m_drawn[led]; i < line; i++)
		m_picture[0].pix(HEIGHT - 1 - i, led) = rgb_t(colour[0], colour[1], colour[2]);
	m_drawn[led] = line;
}

// Each driver has the red LEDs on its first eight outputs, then the green and the
// blue ones, with the leftmost last.
template <unsigned Chip>
void bitzee_flap_state::led_w(offs_t offset, u8 data)
{
	unsigned const led = (Chip * 8) + (7 - (offset & 7));
	draw_led(led, current_line());
	m_led[led][offset >> 3] = data;
}

u32 bitzee_flap_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	bitmap.fill(rgb_t::black(), cliprect);

	// nothing to see with the strip at rest
	if (!m_supply || ((machine().time() - m_swing_start) > attotime::from_msec(75)))
		return 0;

	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		int const line = y + m_shift[1];
		if ((line < 0) || (line >= HEIGHT * PIXEL))
			continue;

		u32 const *const src = &m_picture[1].pix(line / PIXEL);
		u32 *const dst = &bitmap.pix(y);
		for (int x = cliprect.left(); x <= cliprect.right(); x++)
			dst[x] = src[x / PIXEL];
	}
	return 0;
}

void bitzee_flap_state::bitzeehp(machine_config &config)
{
	GPCE5(config, m_maincpu, 81'920'000, "spi"); // internal oscillator
	m_maincpu->add_route(ALL_OUTPUTS, "speaker", 1.0);
	m_maincpu->port_out<0>().set(FUNC(bitzee_flap_state::porta_w));
	m_maincpu->port_out<1>().set(FUNC(bitzee_flap_state::portb_w));
	m_maincpu->spi1_cs().set([this] (int state) { if (state) m_spiflash->set_ready(); });
	m_maincpu->spi1_tx().set(m_spiflash, FUNC(generic_spi_flash_device::write));
	m_maincpu->spi1_rx().set(m_spiflash, FUNC(generic_spi_flash_device::read));
	m_maincpu->spi2_tx().set(FUNC(bitzee_flap_state::spi2_w));
	m_maincpu->spi2_rx().set(FUNC(bitzee_flap_state::spi2_r));
	m_maincpu->adc_in<2>().set(FUNC(bitzee_flap_state::battery_r));
	m_maincpu->adc_in<3>().set_constant(1650); // room temperature
	m_maincpu->pwm_out<0>().set(FUNC(bitzee_flap_state::coil_w));

	GENERIC_SPI_FLASH(config, m_spiflash);
	m_spiflash->set_jedec_manufacturer(0x20);
	m_spiflash->set_jedec_memtype(0x40);
	m_spiflash->set_jedec_capacity(0x17);
	m_spiflash->set_device_id(0x16);
	m_spiflash->set_security_registers(3);

	N55P243(config, m_leds[0]);
	m_leds[0]->set_select_register(0x4a);
	m_leds[0]->output_cb().set(FUNC(bitzee_flap_state::led_w<0>));
	m_leds[0]->enable_cb().set(FUNC(bitzee_flap_state::led_enable_w));
	N55P243(config, m_leds[1]);
	m_leds[1]->set_select_register(0x4d);
	m_leds[1]->output_cb().set(FUNC(bitzee_flap_state::led_w<1>));
	N55P243(config, m_leds[2]);
	m_leds[2]->set_select_register(0x4c);
	m_leds[2]->output_cb().set(FUNC(bitzee_flap_state::led_w<2>));

	SC7A20H(config, m_accel);
	m_accel->x_in().set(FUNC(bitzee_flap_state::accel_r<0>));
	m_accel->y_in().set(FUNC(bitzee_flap_state::accel_r<1>));
	m_accel->z_in().set(FUNC(bitzee_flap_state::accel_r<2>));

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(WIDTH * PIXEL, HEIGHT * PIXEL);
	screen.set_visarea_full();
	screen.set_screen_update(FUNC(bitzee_flap_state::screen_update));

	SPEAKER(config, "speaker").front_center();
}


ROM_START( bitzeedh )
	ROM_REGION16_LE( 0x800000, "spi", 0 )
	ROM_LOAD( "bitzee_doghouse_xm25qh64c.u3", 0x000000, 0x800000, CRC(0963e24c) SHA1(a95cc51433263c50a46825ab8ad0f8f3c55d67be) )
ROM_END

ROM_START( bitzeehp )
	ROM_REGION16_LE( 0x800000, "spi", 0 )
	ROM_LOAD( "xm25qh64d.u5", 0x000000, 0x800000, CRC(1f5c61c0) SHA1(49f5e72cf11936eb309c0045b37e35e29f3b8e20) )
ROM_END

} // anonymous namespace


//    year  name      parent  compat  machine   input     class                  init        company        fullname           flags
CONS( 2026, bitzeedh, 0,      0,      bitzeedh, bitzeedh, bitzee_doghouse_state, empty_init, "Spin Master", "Bitzee Doghouse", MACHINE_IMPERFECT_SOUND | MACHINE_SUPPORTS_SAVE )
CONS( 2025, bitzeehp, 0,      0,      bitzeehp, bitzeehp, bitzee_flap_state,     empty_init, "Spin Master", "Bitzee Wizarding World Harry Potter", MACHINE_IMPERFECT_SOUND | MACHINE_SUPPORTS_SAVE )
