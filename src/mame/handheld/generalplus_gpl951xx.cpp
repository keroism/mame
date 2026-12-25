// license:BSD-3-Clause
// copyright-holders:David Haywood

#include "emu.h"

#include "tamasma_card.h"
#include "unknown_bftetris_lcdc.h"

#include "machine/generalplus_gpl951xx_soc.h"
#include "machine/generic_spi_flash.h"
#include "machine/lis3dh.h"

#include "sound/adc.h"

#include "video/st7735_lcdc.h"

#include "screen.h"
#include "speaker.h"

#include <cmath>

#include "bubltea.lh"
#include "pixtube.lh"
#include "tamasmrt.lh"


namespace {

class generalplus_gpl951xx_game_state : public driver_device
{
public:
	generalplus_gpl951xx_game_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_screen(*this, "screen"),
		m_genspi(*this, "spi"),
		m_io(*this, "IN%u", 0U),
		m_adc(*this, "ADC%u", 0U),
		m_lcdc(*this, "lcdc"),
		m_st7735(*this, "st7735"),
		m_finger(*this, "FINGER")
	{
	}

	void bfpacman(machine_config &config) ATTR_COLD;
	void fixitflx(machine_config &config) ATTR_COLD;
	void wiwcs(machine_config &config) ATTR_COLD;
	void poke(machine_config &config) ATTR_COLD;
	void pixlstar(machine_config &config) ATTR_COLD;
	void flufflav(machine_config &config) ATTR_COLD;
	void puni(machine_config &config) ATTR_COLD;
	void bubltea(machine_config &config) ATTR_COLD;
	void dsgnpal(machine_config &config) ATTR_COLD;
	void bftetris(machine_config &config) ATTR_COLD;
	void pink218(machine_config &config) ATTR_COLD;

	void init_fif() ATTR_COLD;
	void init_pink218() ATTR_COLD;

	int puni_poke_r();
	int puni_beam_r();
	template <unsigned N> int puni_pad_r();
	int punifrnd_sensor_r();

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void gpl951xx(machine_config &config) ATTR_COLD;
	void i80_panel(machine_config &config) ATTR_COLD;

	u32 bftetris_screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);
	u32 st7735_screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	template <u8 Port> u16 port_r();
	template <u8 Port> u16 adc_r();

	void porta_w(u16 data);
	void portb_w(u16 data);
	void pixlstar_portb_w(u16 data);

	void spi_reset(u8 data);
	void spi_access_from_soc(u8 data);
	void spi_cmd_access_from_soc(u8 data);

	void lcd_i80_cmd(u16 data);
	void lcd_i80_data(u16 data);

	void st7735_i80_cmd(u16 data);
	void st7735_i80_data(u16 data);

	required_device<generalplus_gpl951xx_device> m_maincpu;
	required_device<screen_device> m_screen;
	required_device<generic_spi_flash_device> m_genspi;
	required_ioport_array<6> m_io;
	required_ioport_array<6> m_adc;
	required_device<bftetris_lcdc_device> m_lcdc;
	optional_device<st7735_lcdc_device> m_st7735;
	optional_ioport m_finger;

	u16 m_iob_out = 0;
};


// The light tubes either side of the screen are lit by five RGB LEDs on an
// unidentified chip on SPI0, selected by IOC12. The game only writes to it,
// two bytes per access: the register with bit 7 set, then the value. The
// game's LED table at 0x4f787 gives the red, green and blue register of each
// LED, and it drives them from 0 to about 0x60. LED 0 sits in the lever
// housing. A pull leaning left runs the light on through LEDs 2 and 1 and out
// of the pipe drawn at the right edge of the screen, a pull leaning right
// through LEDs 3 and 4 and out of the pipe at the top, which matches the
// right tube running up the side and the left tube looping over the top in
// the product photos.
class pixtube_state : public generalplus_gpl951xx_game_state
{
public:
	pixtube_state(const machine_config &mconfig, device_type type, const char *tag) :
		generalplus_gpl951xx_game_state(mconfig, type, tag),
		m_tube_led(*this, "tube_led%u.%u", 0U, 0U)
	{
	}

	void pixtube(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

private:
	// red, green and blue registers of each LED
	static constexpr u8 TUBE_LED_REGS[5][3] = {
		{ 0x2d, 0x2e, 0x3e },
		{ 0x1c, 0x1d, 0x1e },
		{ 0x1f, 0x2b, 0x2c },
		{ 0x2f, 0x33, 0x37 },
		{ 0x3b, 0x3c, 0x3d } };

	void portc_w(u16 data);
	void tube_spi_w(u8 data);
	void update_tube_leds();

	output_finder<5, 3> m_tube_led; // .0 red, .1 green, .2 blue

	u8 m_tube_regs[0x80];
	bool m_tube_selected = false;
	u8 m_tube_bytes = 0;
	u8 m_tube_cmd = 0;
};


// The TamaSma Card slot takes cards with an SPI flash on SPI0, selected by
// IOC12. IOC10 switches the card supply on while low, and IOC9 detects a card.
// A card ties IOC9 to its supply, so it reads low with the slot switched off
// and high with it on: the game looks for a low with the pull-up to find a
// card, and its firmware updater waits for a high with the pull-down. With
// the slot empty IOC9 floats and reads its own pull resistor. IOC12 reads
// high only while the slot is powered, as it is pulled up from the switched
// supply; the game waits for that after switching the slot on and off.
//
// The accelerometer on I2C (an LIS3DH or a part compatible with it) counts
// steps, awake and in standby, with its FIFO filling at 50Hz and its
// watermark output on EXT0. Motion is made up from the Walk and Shake
// inputs.
//
// The microphone goes to the SoC's MIC ADC. When the character is called
// out to, it listens for a sample over half of full scale.
class tamasmrt_state : public generalplus_gpl951xx_game_state
{
public:
	tamasmrt_state(const machine_config &mconfig, device_type type, const char *tag) :
		generalplus_gpl951xx_game_state(mconfig, type, tag),
		m_accel(*this, "accel"),
		m_micadc(*this, "micadc"),
		m_card(*this, "card"),
		m_touch(*this, "TOUCH"),
		m_motion(*this, "MOTION")
	{
	}

	void tamasmrt(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	u16 portc_r();
	void portc_w(u16 data);
	u8 cts_r(offs_t channel);
	template <int Axis> u16 accel_r();

	required_device<lis3dh_device> m_accel;
	required_device<adc16_device> m_micadc;
	required_device<tamasma_card_slot_device> m_card;
	required_ioport m_touch;
	required_ioport m_motion;

	u16 m_portc_out = 0;
};


// The Monster Balls have a Decide button on the front and Left and Right
// buttons on the back, on IOA1, IOA0 and IOA2. The ball springs open when its
// latch is released, either by Decide, which pushes the latch as on a real
// Poke Ball, or by a solenoid on IOB4 (IOB5 on pokeissh), and IOA3 reads high
// while it's closed. The game drives the solenoid only while IOA3 reads the
// ball closed: pokgoget fires it at power on, when Decide is pressed with the
// ball closed, and when a catch is over, after shaking the closed ball with
// the vibration motor on IOB5. pokeissh sleeps until Decide wakes it, and
// goes back to sleep unless Decide is still held with the ball open once it
// has started up. It also wakes on IOF15, which it doesn't read. A real time
// clock at A2h on I2C on IOF13 and IOF14 (SCL and SDA) isn't emulated
// (pokgoget, a PCF8563 or a part compatible with it), and neither is the
// motion sensor at 6Ch on the same lines (pokemech, a Senodia SH3001 or a
// part compatible with it), which pokemech needs to play.
class pokeball_state : public generalplus_gpl951xx_game_state
{
public:
	pokeball_state(const machine_config &mconfig, device_type type, const char *tag) :
		generalplus_gpl951xx_game_state(mconfig, type, tag)
	{
	}

	void pokeball(machine_config &config) ATTR_COLD;
	void pokeissh(machine_config &config) ATTR_COLD;

	int ball_closed_r() { return m_ball_closed ? 1 : 0; }
	DECLARE_INPUT_CHANGED_MEMBER(decide_changed);
	DECLARE_INPUT_CHANGED_MEMBER(close_ball);

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	bool latch_released() const { return BIT(m_iob_out, m_solenoid_bit) || BIT(m_io[0]->read(), 1); }
	void portb_w(u16 data);

	u8 m_solenoid_bit = 4; // IOB bit driving the latch solenoid
	bool m_ball_closed = true; // the toy is put away closed
};

// The Mocchimaruzu pets light the screen from IOB0, Timer A's PWM output. They
// have five to ten levels to choose from, dim the light when left alone and turn
// it off to sleep; segapet3 also sets the picture up behind a dark screen.
class segapet_state : public generalplus_gpl951xx_game_state
{
public:
	segapet_state(const machine_config &mconfig, device_type type, const char *tag) :
		generalplus_gpl951xx_game_state(mconfig, type, tag)
	{
	}

	void segapet(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);
	void backlight_w(u16 data);

	u16 m_backlight = 0; // brightness, 0 to 100h
};

u32 generalplus_gpl951xx_game_state::bftetris_screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	return m_lcdc->render_to_bitmap(screen, bitmap, cliprect);
}

u32 generalplus_gpl951xx_game_state::st7735_screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	return m_st7735->render_to_bitmap(screen, bitmap, cliprect);
}

template <u8 Port>
u16 generalplus_gpl951xx_game_state::port_r()
{
	u16 data = m_io[Port]->read();
	logerror("Port %c Read: %04x\n", 'A'+Port, data);
	return data;
}

template <u8 Port>
u16 generalplus_gpl951xx_game_state::adc_r()
{
	u16 data = m_adc[Port]->read();
	return data;
}

int generalplus_gpl951xx_game_state::puni_poke_r()
{
	// pressing the d-pad also closes the finger contact (the game only
	// accepts a d-pad wake from sleep if the contact is closed as well)
	return (m_finger->read() & 0xf1) ? 1 : 0;
}

int generalplus_gpl951xx_game_state::puni_beam_r()
{
	// a finger interacting with the d-pad or contact breaks the IR beam too
	return (m_finger->read() & 0xf3) ? 1 : 0;
}

template <unsigned N>
int generalplus_gpl951xx_game_state::puni_pad_r()
{
	return BIT(m_finger->read(), 4 + N);
}

int generalplus_gpl951xx_game_state::punifrnd_sensor_r()
{
	// modulated IR proximity sensor instead of a contact: the game toggles the
	// IR LED on IOB6 through the buffer register and expects the sensor to
	// read low with the LED off and high with the LED on while a finger is in
	return ((m_finger->read() & 0xf3) && !BIT(m_iob_out, 6)) ? 1 : 0;
}

void generalplus_gpl951xx_game_state::porta_w(u16 data)
{
	logerror("%s: Port A:WRITE %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_game_state::portb_w(u16 data)
{
	m_iob_out = data;
}

void generalplus_gpl951xx_game_state::machine_start()
{
	m_genspi->set_rom_ptr(memregion("spi")->base());
	m_genspi->set_rom_size(memregion("spi")->bytes());
	m_maincpu->set_spi_romregion(memregion("spi")->base(), memregion("spi")->bytes());

	save_item(NAME(m_iob_out));
}

void generalplus_gpl951xx_game_state::machine_reset()
{
	m_maincpu->reset(); // reset CPU so vector gets read etc.
}

void segapet_state::machine_start()
{
	generalplus_gpl951xx_game_state::machine_start();

	save_item(NAME(m_backlight));
}

void segapet_state::backlight_w(u16 data)
{
	// the light is proportional to the duty cycle, the pixel values are not
	m_backlight = std::lround(std::pow(data / 65535.0, 1.0 / 2.2) * 0x100);
}

u32 segapet_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	const u32 result = m_maincpu->screen_update(screen, bitmap, cliprect);
	if (m_backlight == 0x100)
		return result;

	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		u32 *const line = &bitmap.pix(y);
		for (int x = cliprect.left(); x <= cliprect.right(); x++)
		{
			const rgb_t pix(line[x]);
			line[x] = rgb_t((pix.r() * m_backlight) >> 8, (pix.g() * m_backlight) >> 8, (pix.b() * m_backlight) >> 8);
		}
	}
	return result;
}

void pixtube_state::machine_start()
{
	generalplus_gpl951xx_game_state::machine_start();

	save_item(NAME(m_tube_regs));
	save_item(NAME(m_tube_selected));
	save_item(NAME(m_tube_bytes));
	save_item(NAME(m_tube_cmd));
}

void pixtube_state::machine_reset()
{
	generalplus_gpl951xx_game_state::machine_reset();

	std::fill(std::begin(m_tube_regs), std::end(m_tube_regs), 0);
	update_tube_leds();
}

void pixtube_state::device_post_load()
{
	update_tube_leds();
}

void pixtube_state::update_tube_leds()
{
	for (int led = 0; led < 5; led++)
		for (int c = 0; c < 3; c++)
			m_tube_led[led][c] = m_tube_regs[TUBE_LED_REGS[led][c]];
}

void pixtube_state::portc_w(u16 data)
{
	// IOC12 is the active low chip select of the LED chip
	const bool selected = !BIT(data, 12);
	if (selected && !m_tube_selected)
		m_tube_bytes = 0;
	m_tube_selected = selected;
}

void pixtube_state::tube_spi_w(u8 data)
{
	if (!m_tube_selected)
		return;

	if (m_tube_bytes == 0)
	{
		m_tube_cmd = data;
	}
	else if (m_tube_bytes == 1 && BIT(m_tube_cmd, 7))
	{
		const u8 reg = m_tube_cmd & 0x7f;
		m_tube_regs[reg] = data;
		for (int led = 0; led < 5; led++)
			for (int c = 0; c < 3; c++)
				if (TUBE_LED_REGS[led][c] == reg)
					m_tube_led[led][c] = data;
	}
	else
	{
		logerror("LED chip: unexpected byte %02x after command %02x\n", data, m_tube_cmd);
	}

	if (m_tube_bytes < 0xff)
		m_tube_bytes++;
}

void tamasmrt_state::machine_start()
{
	generalplus_gpl951xx_game_state::machine_start();

	save_item(NAME(m_portc_out));
}

void tamasmrt_state::machine_reset()
{
	generalplus_gpl951xx_game_state::machine_reset();

	portc_w(0);
}

u16 tamasmrt_state::portc_r()
{
	u16 data = m_io[2]->read() & ~0x1200;

	if (m_card->exists() ? !BIT(m_portc_out, 10) : BIT(m_portc_out, 9)) // card detect
		data |= 0x0200;
	if (!BIT(m_portc_out, 10)) // card chip select, pulled up from the switched supply
		data |= 0x1000;

	return data;
}

// the game drives IOC12 as an output whenever it talks to the card
void tamasmrt_state::portc_w(u16 data)
{
	m_portc_out = data;
	m_card->power_w(!BIT(data, 10));
	m_card->cs_w(BIT(data, 12));
}

// The touch pads are on CTS channels 8 to 11. The game takes a change of
// three times its touch threshold for drift and follows it with the
// baseline, so a finger is put at about twice the threshold: under 3% of
// the pad's count.
u8 tamasmrt_state::cts_r(offs_t channel)
{
	if (channel < 8 || channel > 11)
		return 0;
	return BIT(m_touch->read(), channel - 8) ? 70 : 0;
}

// Acceleration in milli-g with the toy lying face up. Walking takes 1.8
// steps a second: each step jolts it up and down, sharper on the heel
// strike, and the arm swings it once a stride. Shaking swings it hard six
// times a second.
template <int Axis>
u16 tamasmrt_state::accel_r()
{
	const double t = machine().time().as_double();
	const u8 motion = m_motion->read();
	double mg = (Axis == 2) ? 1000.0 : 0.0;

	if (BIT(motion, 0))
	{
		const double step = 2.0 * M_PI * 1.8 * t;
		if (Axis == 0)
			mg += 300.0 * sin(step / 2.0);
		else if (Axis == 2)
			mg += 400.0 * sin(step) + 150.0 * sin(2.0 * step);
	}
	if (BIT(motion, 1))
	{
		if (Axis == 0)
			mg += 1500.0 * sin(2.0 * M_PI * 6.0 * t);
		else if (Axis == 1)
			mg += 600.0 * sin(2.0 * M_PI * 6.0 * t + 1.0);
	}

	return u16(s16(std::lround(mg)));
}

void pokeball_state::machine_start()
{
	generalplus_gpl951xx_game_state::machine_start();

	save_item(NAME(m_ball_closed));
}

INPUT_CHANGED_MEMBER(pokeball_state::decide_changed)
{
	if (newval)
		m_ball_closed = false;
}

INPUT_CHANGED_MEMBER(pokeball_state::close_ball)
{
	// the latch only catches while nothing holds it released
	if (newval && !latch_released())
		m_ball_closed = true;
}

void pokeball_state::portb_w(u16 data)
{
	generalplus_gpl951xx_game_state::portb_w(data);

	if (BIT(data, m_solenoid_bit))
		m_ball_closed = false;
}

// default port structure for debugging inputs
#define DEBUG_PORT(_name) \
	PORT_START(#_name) \
	PORT_DIPNAME( 0x0001, 0x0001, #_name ":0001" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0001, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0002, 0x0002, #_name ":0002" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0002, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0004, 0x0004, #_name ":0004" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0004, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0008, 0x0008, #_name ":0008" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0008, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0010, 0x0010, #_name ":0010" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0010, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0020, 0x0020, #_name ":0020" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0020, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0040, 0x0040, #_name ":0040" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0040, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0080, 0x0080, #_name ":0080" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0080, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0100, 0x0100, #_name ":0100" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0100, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0200, 0x0200, #_name ":0200" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0200, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0400, 0x0400, #_name ":0400" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0400, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x0800, 0x0800, #_name ":0800" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x0800, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x1000, 0x1000, #_name ":1000" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x1000, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x2000, 0x2000, #_name ":2000" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x2000, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x4000, 0x4000, #_name ":4000" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x4000, DEF_STR( On ) ) \
	PORT_DIPNAME( 0x8000, 0x8000, #_name ":8000" ) \
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) ) \
	PORT_DIPSETTING(      0x8000, DEF_STR( On ) )

static INPUT_PORTS_START( base )
	DEBUG_PORT(IN0)
	DEBUG_PORT(IN1)
	DEBUG_PORT(IN2)
	DEBUG_PORT(IN3)
	DEBUG_PORT(IN4)
	DEBUG_PORT(IN5)

	PORT_START("ADC0")
	PORT_BIT( 0xffff, IP_ACTIVE_HIGH, IPT_UNKNOWN )
	PORT_START("ADC1")
	PORT_BIT( 0xffff, IP_ACTIVE_HIGH, IPT_UNKNOWN )
	PORT_START("ADC2")
	PORT_BIT( 0xffff, IP_ACTIVE_HIGH, IPT_UNKNOWN )
	PORT_START("ADC3")
	PORT_BIT( 0xffff, IP_ACTIVE_HIGH, IPT_UNKNOWN )
	PORT_START("ADC4")
	PORT_BIT( 0xffff, IP_ACTIVE_HIGH, IPT_UNKNOWN )
	PORT_START("ADC5")
	PORT_BIT( 0xffff, IP_ACTIVE_HIGH, IPT_UNKNOWN )
INPUT_PORTS_END

static INPUT_PORTS_START( bfmpac )
	PORT_INCLUDE(base)

	PORT_MODIFY("IN2")
	PORT_DIPNAME( 0x0001, 0x0000, "0" )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x0001, DEF_STR( On ) )
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_START1 )
	PORT_DIPNAME( 0x0004, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x0004, DEF_STR( On ) )
	PORT_BIT( 0x0008, IP_ACTIVE_HIGH, IPT_BUTTON1 )
	PORT_BIT( 0x0010, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT )
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT )
	PORT_BIT( 0x0040, IP_ACTIVE_HIGH, IPT_JOYSTICK_DOWN )
	PORT_BIT( 0x0080, IP_ACTIVE_HIGH, IPT_JOYSTICK_UP )
	PORT_DIPNAME( 0x0100, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x0100, DEF_STR( On ) )
	PORT_DIPNAME( 0x0200, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x0200, DEF_STR( On ) )
	PORT_DIPNAME( 0x0400, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x0400, DEF_STR( On ) )
	PORT_DIPNAME( 0x0800, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x0800, DEF_STR( On ) )
	PORT_DIPNAME( 0x1000, 0x1000, "Demo Play" ) // the units have a strip of paper that you must rip out to disable display / demo mode, this is probably related to that, have to press start to make it run a demo cycle?
	PORT_DIPSETTING(      0x1000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( On ) )
	PORT_DIPNAME( 0x2000, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x2000, DEF_STR( On ) )
	PORT_DIPNAME( 0x4000, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x4000, DEF_STR( On ) )
	PORT_DIPNAME( 0x8000, 0x0000, DEF_STR( Unknown ) )
	PORT_DIPSETTING(      0x0000, DEF_STR( Off ) )
	PORT_DIPSETTING(      0x8000, DEF_STR( On ) )
INPUT_PORTS_END

static INPUT_PORTS_START( bfspyhnt )
	PORT_INCLUDE( bfmpac )

	PORT_MODIFY("IN2")
	PORT_BIT( 0x4000, IP_ACTIVE_HIGH, IPT_BUTTON2 )
INPUT_PORTS_END

static INPUT_PORTS_START( pokeball )
	PORT_INCLUDE( base )

	PORT_MODIFY("IN0")
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_NAME("Left")
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Decide") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(pokeball_state::decide_changed), 0)
	PORT_BIT( 0x0004, IP_ACTIVE_HIGH, IPT_BUTTON3 ) PORT_NAME("Right")
	PORT_BIT( 0x0008, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(pokeball_state::ball_closed_r))

	PORT_START("BALL")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON4 ) PORT_NAME("Close Ball") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(pokeball_state::close_ball), 0)

	PORT_MODIFY("ADC5") // battery voltage sense, the game warns of a flat battery and powers off at 0x8000 and below
	PORT_CONFNAME( 0xffff, 0xa000, "Battery Level" )
	PORT_CONFSETTING(      0xa000, "Normal" )
	PORT_CONFSETTING(      0x0000, "Empty" )
INPUT_PORTS_END

// the ball doesn't open, and Decide moves to IOA0
static INPUT_PORTS_START( pokemech )
	PORT_INCLUDE( base )

	PORT_MODIFY("IN0")
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Decide")
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_NAME("Left")
	PORT_BIT( 0x0004, IP_ACTIVE_HIGH, IPT_BUTTON3 ) PORT_NAME("Right")

	PORT_MODIFY("ADC0") // battery voltage sense, the game warns of a flat battery and powers off at 0x8800 and below
	PORT_CONFNAME( 0xffff, 0xa000, "Battery Level" )
	PORT_CONFSETTING(      0xa000, "Normal" )
	PORT_CONFSETTING(      0x0000, "Empty" )
INPUT_PORTS_END

static INPUT_PORTS_START( pixlstar )
	PORT_INCLUDE( base )

	// closing the sliding front shows a silhouette of the Pixel Star for 20
	// seconds before the toy switches itself off; opening the front or
	// pressing a button switches it back on
	PORT_MODIFY("IN5")
	PORT_BIT( 0x0200, IP_ACTIVE_LOW, IPT_BUTTON3 ) PORT_NAME("Select")
	PORT_BIT( 0x0400, IP_ACTIVE_LOW, IPT_BUTTON4 ) PORT_NAME("Back")
	PORT_BIT( 0x0800, IP_ACTIVE_LOW, IPT_BUTTON2 ) PORT_NAME("Right")
	PORT_BIT( 0x1000, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("Left")
	PORT_BIT( 0x2000, IP_ACTIVE_LOW, IPT_BUTTON5 ) PORT_NAME("Close Front") PORT_TOGGLE
	// IOF14 is read as a sixth key with a short debounce, it doesn't wake the
	// toy or count as activity; what it is connected to is unknown

	PORT_MODIFY("ADC5") // battery voltage sense, the game waits for a nonzero reading and switches itself off at 9CDFh or below
	PORT_CONFNAME( 0xffff, 0xe000, "Battery Level" )
	PORT_CONFSETTING(      0xe000, "Normal" )
	PORT_CONFSETTING(      0x9000, "Low" )
INPUT_PORTS_END

static INPUT_PORTS_START( puni )
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1") // d-pad on IOB1-IOB4, finger contact on IOB5, IR optical interrupter on IOB6
	// all six lines are affected by a single finger, so the physical inputs
	// live on the FINGER port and the port bits are derived from them
	PORT_BIT( 0x0002, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<0>))
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<1>))
	PORT_BIT( 0x0008, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<2>))
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<3>))
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_poke_r)) // contact closed by the finger pressing down
	PORT_BIT( 0x0040, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_beam_r)) // phototransistor pulls the pin low unless a finger breaks the beam

	PORT_START("FINGER")
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_BUTTON4 ) PORT_NAME("Poke Finger")
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_BUTTON5 ) PORT_NAME("Hover Finger")
	PORT_BIT( 0x0010, IP_ACTIVE_HIGH, IPT_JOYSTICK_UP )
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_JOYSTICK_DOWN )
	PORT_BIT( 0x0040, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT )
	PORT_BIT( 0x0080, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT )

	PORT_MODIFY("IN5")
	PORT_BIT( 0x2000, IP_ACTIVE_LOW, IPT_BUTTON1 )
	PORT_BIT( 0x4000, IP_ACTIVE_LOW, IPT_BUTTON2 )
	PORT_BIT( 0x8000, IP_ACTIVE_LOW, IPT_BUTTON3 )

	PORT_MODIFY("ADC5") // battery voltage sense, game locks up on a low battery warning screen if this reads too low
	PORT_CONFNAME( 0xffff, 0xffff, "Battery Level" )
	PORT_CONFSETTING(      0xffff, "Full" )
	PORT_CONFSETTING(      0x0000, "Empty" )
INPUT_PORTS_END

static INPUT_PORTS_START( punirunea ) // the HXR-1 PCB wires the pad and buttons active high, has a 4th button on IOF8, and uses a modulated IR proximity sensor for the finger
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1") // d-pad on IOB1-IOB4, IR proximity sensor on IOB5 (LED driven on IOB6)
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<0>))
	PORT_BIT( 0x0004, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<1>))
	PORT_BIT( 0x0008, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<2>))
	PORT_BIT( 0x0010, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<3>))
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::punifrnd_sensor_r))

	PORT_START("FINGER")
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_BUTTON5 ) PORT_NAME("Poke Finger")
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_BUTTON6 ) PORT_NAME("Hover Finger")
	PORT_BIT( 0x0010, IP_ACTIVE_HIGH, IPT_JOYSTICK_UP )
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_JOYSTICK_DOWN )
	PORT_BIT( 0x0040, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT )
	PORT_BIT( 0x0080, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT )

	PORT_MODIFY("IN5")
	PORT_BIT( 0x0100, IP_ACTIVE_HIGH, IPT_BUTTON1 )
	PORT_BIT( 0x2000, IP_ACTIVE_HIGH, IPT_BUTTON2 )
	PORT_BIT( 0x4000, IP_ACTIVE_HIGH, IPT_BUTTON3 )
	PORT_BIT( 0x8000, IP_ACTIVE_HIGH, IPT_BUTTON4 )

	PORT_MODIFY("ADC5") // battery voltage sense, game locks up on a low battery warning screen if this reads too low
	PORT_CONFNAME( 0xffff, 0xffff, "Battery Level" )
	PORT_CONFSETTING(      0xffff, "Full" )
	PORT_CONFSETTING(      0x0000, "Empty" )
INPUT_PORTS_END

static INPUT_PORTS_START( punifrnd )
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1") // IR proximity sensor on IOB5 (LED driven on IOB6), IOB1-IOB4 are used by the IR communication hardware
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::punifrnd_sensor_r))

	PORT_MODIFY("IN2") // d-pad on IOC9-IOC12 instead of IOB1-IOB4
	PORT_BIT( 0x0200, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<0>))
	PORT_BIT( 0x0400, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<1>))
	PORT_BIT( 0x0800, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<2>))
	PORT_BIT( 0x1000, IP_ACTIVE_LOW, IPT_CUSTOM ) PORT_READ_LINE_MEMBER(FUNC(generalplus_gpl951xx_game_state::puni_pad_r<3>))

	PORT_MODIFY("IN5")
	PORT_BIT( 0x2000, IP_ACTIVE_LOW, IPT_BUTTON1 )
	PORT_BIT( 0x4000, IP_ACTIVE_LOW, IPT_BUTTON2 )
	PORT_BIT( 0x8000, IP_ACTIVE_LOW, IPT_BUTTON3 )

	PORT_MODIFY("ADC5") // battery voltage sense, game locks up on a low battery warning screen if this reads too low
	PORT_CONFNAME( 0xffff, 0xffff, "Battery Level" )
	PORT_CONFSETTING(      0xffff, "Full" )
	PORT_CONFSETTING(      0x0000, "Empty" )

	PORT_START("FINGER")
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_BUTTON4 ) PORT_NAME("Poke Finger")
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_BUTTON5 ) PORT_NAME("Hover Finger")
	PORT_BIT( 0x0010, IP_ACTIVE_HIGH, IPT_JOYSTICK_UP )
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_JOYSTICK_DOWN )
	PORT_BIT( 0x0040, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT )
	PORT_BIT( 0x0080, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT )
INPUT_PORTS_END

// the controls are the soft face of the toy: two cheeks to knead with the nose
// between them; the games don't start at a battery reading of 85D0h or below
static INPUT_PORTS_START( segapet_base )
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1")
	PORT_BIT( 0x0008, IP_ACTIVE_LOW, IPT_BUTTON2 ) PORT_NAME("Nose (OK)")

	PORT_MODIFY("ADC5") // battery voltage sense
	PORT_CONFNAME( 0xffff, 0xa000, "Battery Level" )
	PORT_CONFSETTING(      0xa000, "Normal" )
	PORT_CONFSETTING(      0x8000, "Empty" )
INPUT_PORTS_END

// each cheek has two contacts, which only the key test tells apart; hold both
// inner ones at power on for the test mode
static INPUT_PORTS_START( segapet1 )
	PORT_INCLUDE(segapet_base)

	PORT_MODIFY("IN1")
	PORT_BIT( 0x0002, IP_ACTIVE_LOW, IPT_BUTTON4 ) PORT_NAME("Left Cheek, Outer (Back)")
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("Left Cheek, Inner (Back)")
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_BUTTON3 ) PORT_NAME("Right Cheek, Inner (Next)")
	PORT_BIT( 0x0020, IP_ACTIVE_LOW, IPT_BUTTON5 ) PORT_NAME("Right Cheek, Outer (Next)")
INPUT_PORTS_END

// the cat has paws to press as well; hold the cheeks and the nose at power on
// for the test mode
static INPUT_PORTS_START( segapet2 )
	PORT_INCLUDE(segapet_base)

	PORT_MODIFY("IN1")
	PORT_BIT( 0x0002, IP_ACTIVE_LOW, IPT_BUTTON4 ) PORT_NAME("Left Paw (Cancel)")
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("Left Cheek (Previous)")
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_BUTTON3 ) PORT_NAME("Right Cheek (Next)")
	PORT_BIT( 0x0020, IP_ACTIVE_LOW, IPT_BUTTON5 ) PORT_NAME("Right Paw (Cancel)")
INPUT_PORTS_END

// the ears fold shut, which makes the pet go stiff; hold both cheeks at power
// on for the test mode
static INPUT_PORTS_START( segapet3 )
	PORT_INCLUDE(segapet_base)

	PORT_MODIFY("IN1")
	PORT_BIT( 0x0002, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("Left Cheek (Back)")
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_BUTTON4 ) PORT_NAME("Left Ear")
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_BUTTON3 ) PORT_NAME("Right Cheek (Next)")
	PORT_BIT( 0x0020, IP_ACTIVE_LOW, IPT_BUTTON5 ) PORT_NAME("Right Ear")
INPUT_PORTS_END

static INPUT_PORTS_START( smkfrnd )
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1")
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("<")
	PORT_BIT( 0x0008, IP_ACTIVE_LOW, IPT_BUTTON2 ) PORT_NAME("OK")
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_BUTTON3 ) PORT_NAME(">")
	PORT_BIT( 0x0020, IP_ACTIVE_LOW, IPT_BUTTON4 ) PORT_NAME("Cancel")

	PORT_MODIFY("ADC5")
	PORT_BIT( 0xffff, IP_ACTIVE_LOW, IPT_UNKNOWN )
INPUT_PORTS_END

static INPUT_PORTS_START( bubltea ) // has 3 surface buttons and the straw
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1")
	// the straw sweeping through the drink triggers two movement sensors; the
	// game reacts to the pulses (alternate left/right to stir)
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT ) PORT_NAME("Straw Left")
	PORT_BIT( 0x0004, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT ) PORT_NAME("Straw Right")
	PORT_BIT( 0x0008, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("Power / Next")
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_BUTTON2 ) PORT_NAME("Straw Press")
	PORT_BIT( 0x0020, IP_ACTIVE_LOW, IPT_BUTTON3 ) PORT_NAME("Increase Value")
	PORT_BIT( 0x0040, IP_ACTIVE_LOW, IPT_BUTTON4 ) PORT_NAME("Back")

	PORT_MODIFY("ADC5") // battery voltage sense, full scale or near-zero readings are rejected
	PORT_CONFNAME( 0xffff, 0xa000, "Battery Level" )
	PORT_CONFSETTING(      0xa000, "Normal" )
	PORT_CONFSETTING(      0x0000, "Empty" )
INPUT_PORTS_END

static INPUT_PORTS_START( pockrmsr ) // three buttons and a doorbell on IOB1-IOB5, plus a sliding cover; no finger
	PORT_INCLUDE(base)

	// the button scan reads port B as ((~portb) >> 1) & 0x1f
	PORT_MODIFY("IN1")
	PORT_BIT( 0x0002, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("Left")     // increases the value during setup
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_BUTTON4 ) PORT_NAME("Doorbell")
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_BUTTON2 ) PORT_NAME("Center")   // moves to the next item during setup
	PORT_BIT( 0x0008, IP_ACTIVE_LOW, IPT_BUTTON3 ) PORT_NAME("Right")    // moves to the previous item during setup
	PORT_BIT( 0x0020, IP_ACTIVE_LOW, IPT_OTHER )   PORT_NAME("Cover (closed)") PORT_TOGGLE

	PORT_MODIFY("ADC5") // battery voltage sense, game locks up on a low battery warning if this reads too low
	PORT_CONFNAME( 0xffff, 0xffff, "Battery Level" )
	PORT_CONFSETTING(      0xffff, "Full" )
	PORT_CONFSETTING(      0x0000, "Empty" )
INPUT_PORTS_END

static INPUT_PORTS_START( pixtube ) // three buttons and the pull and flick lever
	PORT_INCLUDE(base)

	// the game folds IOB1-3, IOB7 and IOC4-5 into one key word; the three
	// buttons under the screen change roles from screen to screen, so they are
	// named by position (in the date setting the left one steps the field up,
	// the middle one moves on to the next field and the right one goes back);
	// leaning the lever left lights the right tube, as the product description
	// says it should
	PORT_MODIFY("IN1")
	PORT_BIT( 0x0002, IP_ACTIVE_LOW,  IPT_BUTTON2 ) PORT_NAME("Left Button")
	PORT_BIT( 0x0004, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Middle Button / Power") // also the PWRKEY, hold about two seconds to power on
	PORT_BIT( 0x0008, IP_ACTIVE_LOW,  IPT_BUTTON3 ) PORT_NAME("Right Button")
	PORT_BIT( 0x0080, IP_ACTIVE_LOW,  IPT_BUTTON4 ) PORT_NAME("Lever Pull") // power builds up while held, releasing flicks

	PORT_MODIFY("IN2") // these read high while the lever leans that way
	PORT_BIT( 0x0010, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT ) PORT_NAME("Lever Left")
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT ) PORT_NAME("Lever Right")

	PORT_MODIFY("ADC5") // battery voltage sense, the game shows a flat battery and powers off on low readings
	PORT_CONFNAME( 0xffff, 0xa000, "Battery Level" )
	PORT_CONFSETTING(      0xa000, "Normal" )
	PORT_CONFSETTING(      0x0000, "Empty" )
INPUT_PORTS_END

static INPUT_PORTS_START( tamasmrt )
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1")
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_BUTTON1 ) PORT_NAME("Button / Power")

	// the touch screen senses a quarter of the screen with each of its four
	// pads, the screens put their controls in the corners to match (in the
	// date setting the top left pad steps the value down, the top right one
	// up, the bottom left one confirms and the bottom right one goes back);
	// the layout lets a click on the screen touch the quarter clicked
	PORT_START("TOUCH") // by CTS channel, from 8
	PORT_BIT( 0x04, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_NAME("Touch Top Left")
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_BUTTON3 ) PORT_NAME("Touch Top Right")
	PORT_BIT( 0x08, IP_ACTIVE_HIGH, IPT_BUTTON4 ) PORT_NAME("Touch Bottom Left")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON5 ) PORT_NAME("Touch Bottom Right")

	// moves the toy for its accelerometer while held
	PORT_START("MOTION")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON6 ) PORT_NAME("Walk")
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_BUTTON7 ) PORT_NAME("Shake")

	// read through the SoC's internal LDOV50 channel; the game warns from
	// about 3.4V and saves and powers off when the battery is flat
	PORT_START("BATTERY")
	PORT_CONFNAME( 0xffff, 0x5555, "Battery Level" )
	PORT_CONFSETTING(      0x5555, "Normal (4.0V)" )
	PORT_CONFSETTING(      0x4800, "Low (3.4V)" )
	PORT_CONFSETTING(      0x4000, "Empty (3.0V)" )
INPUT_PORTS_END

static INPUT_PORTS_START( dsgnpal )
	PORT_INCLUDE(base)

	PORT_MODIFY("IN1")
	PORT_BIT( 0x0001, IP_ACTIVE_LOW, IPT_BUTTON1 )
	PORT_BIT( 0x0002, IP_ACTIVE_LOW, IPT_BUTTON2 )
	PORT_BIT( 0x0004, IP_ACTIVE_LOW, IPT_BUTTON3 )
	PORT_BIT( 0x0008, IP_ACTIVE_LOW, IPT_BUTTON4 )
	PORT_BIT( 0x0010, IP_ACTIVE_LOW, IPT_BUTTON5 )
	PORT_BIT( 0x0020, IP_ACTIVE_LOW, IPT_BUTTON6 )

	PORT_MODIFY("ADC5")
	PORT_BIT( 0xffff, IP_ACTIVE_LOW, IPT_UNKNOWN )
INPUT_PORTS_END

// the SPIFC frames each command with the chip select, which ends the one
// before it but leaves the part's modes, such as 4-byte addressing, alone
void generalplus_gpl951xx_game_state::spi_reset(u8 data)
{
	m_genspi->set_ready();
}

void generalplus_gpl951xx_game_state::spi_access_from_soc(u8 data)
{
	logerror("spi_access_from_soc %02x\n", data);
	m_genspi->write(data);
	m_maincpu->recieve_spi_fifo_data(m_genspi->read());
}

void generalplus_gpl951xx_game_state::spi_cmd_access_from_soc(u8 data)
{
	logerror("spi_cmd_access_from_soc %02x\n", data);
	m_genspi->write(data);
}


void generalplus_gpl951xx_game_state::lcd_i80_cmd(u16 data)
{
	m_lcdc->lcdc_command_w(data);
}

void generalplus_gpl951xx_game_state::lcd_i80_data(u16 data)
{
	m_lcdc->lcdc_data_w(data);
}

void generalplus_gpl951xx_game_state::pixlstar_portb_w(u16 data)
{
	portb_w(data);

	// IOB1 drives the panel's reset: the game pulses it before setting up the
	// panel, and holds it low while the toy is switched off
	m_st7735->reset_w(BIT(data, 1));
}

void generalplus_gpl951xx_game_state::st7735_i80_cmd(u16 data)
{
	m_st7735->lcdc_command_w(data);
}

void generalplus_gpl951xx_game_state::st7735_i80_data(u16 data)
{
	m_st7735->lcdc_data_w(data);
}



void generalplus_gpl951xx_game_state::gpl951xx(machine_config &config)
{
	GPL951XX(config, m_maincpu, 96000000/2, m_screen);
	m_maincpu->porta_in().set(FUNC(generalplus_gpl951xx_game_state::port_r<0>));
	m_maincpu->portb_in().set(FUNC(generalplus_gpl951xx_game_state::port_r<1>));
	m_maincpu->portc_in().set(FUNC(generalplus_gpl951xx_game_state::port_r<2>));
	m_maincpu->portd_in().set(FUNC(generalplus_gpl951xx_game_state::port_r<3>));
	m_maincpu->porte_in().set(FUNC(generalplus_gpl951xx_game_state::port_r<4>));
	m_maincpu->portf_in().set(FUNC(generalplus_gpl951xx_game_state::port_r<5>));
	m_maincpu->porta_out().set(FUNC(generalplus_gpl951xx_game_state::porta_w));
	m_maincpu->portb_out().set(FUNC(generalplus_gpl951xx_game_state::portb_w));
	m_maincpu->adc0_in().set(FUNC(generalplus_gpl951xx_game_state::adc_r<0>));
	m_maincpu->adc1_in().set(FUNC(generalplus_gpl951xx_game_state::adc_r<1>));
	m_maincpu->adc2_in().set(FUNC(generalplus_gpl951xx_game_state::adc_r<2>));
	m_maincpu->adc3_in().set(FUNC(generalplus_gpl951xx_game_state::adc_r<3>));
	m_maincpu->adc4_in().set(FUNC(generalplus_gpl951xx_game_state::adc_r<4>));
	m_maincpu->adc5_in().set(FUNC(generalplus_gpl951xx_game_state::adc_r<5>));

	m_maincpu->set_irq_acknowledge_callback(m_maincpu, FUNC(generalplus_gpl951xx_device::irq_vector_cb));
	m_maincpu->add_route(ALL_OUTPUTS, "speaker", 0.5, 0);
	m_maincpu->add_route(ALL_OUTPUTS, "speaker", 0.5, 1);
	m_maincpu->spi_out().set(FUNC(generalplus_gpl951xx_game_state::spi_access_from_soc));
	m_maincpu->spi_out_cmd().set(FUNC(generalplus_gpl951xx_game_state::spi_cmd_access_from_soc));
	m_maincpu->spi_reset().set(FUNC(generalplus_gpl951xx_game_state::spi_reset));
	m_maincpu->i80_cmd_out().set(FUNC(generalplus_gpl951xx_game_state::lcd_i80_cmd));
	m_maincpu->i80_data_out().set(FUNC(generalplus_gpl951xx_game_state::lcd_i80_data));

	SCREEN(config, m_screen).set_lcd();
	m_screen->set_refresh_hz(30); // is this coming from the LCDC? 60 is definitely too fast for the IRQ rate
	m_screen->set_size(320*2, 262*2);
	m_screen->set_visarea(0, 320-1, 0, 240-1);
	m_screen->set_screen_update("maincpu", FUNC(generalplus_gpl951xx_device::screen_update));

	m_screen->screen_vblank().set(m_maincpu, FUNC(generalplus_gpl951xx_device::vblank));

	UNKNOWN_BFTETRIS_LCDC(config, m_lcdc);

	GENERIC_SPI_FLASH(config, m_genspi);

	SPEAKER(config, "speaker", 2).front();
}

void generalplus_gpl951xx_game_state::bfpacman(machine_config &config)
{
	gpl951xx(config);
	m_genspi->set_jedec_manufacturer(0xc8);
	m_genspi->set_jedec_memtype(0x40);
	m_genspi->set_jedec_capacity(0x14);
}

void generalplus_gpl951xx_game_state::fixitflx(machine_config &config)
{
	gpl951xx(config);
	m_genspi->set_jedec_manufacturer(0xc8);
	m_genspi->set_jedec_memtype(0x40);
	m_genspi->set_jedec_capacity(0x15);
}

void generalplus_gpl951xx_game_state::wiwcs(machine_config &config)
{
	gpl951xx(config);
	m_genspi->set_jedec_manufacturer(0xc8);
	m_genspi->set_jedec_memtype(0x40);
	m_genspi->set_jedec_capacity(0x17);
}

void generalplus_gpl951xx_game_state::poke(machine_config &config)
{
	gpl951xx(config);
	m_genspi->set_jedec_manufacturer(0xc2);
	m_genspi->set_jedec_memtype(0x20);
	m_genspi->set_jedec_capacity(0x19);

	m_screen->set_visarea(0, 128-1, 0, 128-1); // the games set the PPU up for 128x128
	m_screen->set_physical_aspect(1, 1);
}

void pokeball_state::pokeball(machine_config &config)
{
	poke(config);
	m_maincpu->portb_out().set(FUNC(pokeball_state::portb_w));
}

void pokeball_state::pokeissh(machine_config &config)
{
	pokeball(config);
	m_solenoid_bit = 5;
}

void generalplus_gpl951xx_game_state::pixlstar(machine_config &config)
{
	gpl951xx(config);
	m_genspi->set_jedec_manufacturer(0xc2);
	m_genspi->set_jedec_memtype(0x20);
	m_genspi->set_jedec_capacity(0x18);

	m_screen->set_visarea(0, 240-1, 0, 240-1);
	m_screen->set_physical_aspect(1, 1);

	// the 1.3" panel's init sequence (porch, gate, VCOM and power settings
	// B2h-D0h, 14 byte E0h/E1h tables) is for an ST7789V, which matches the
	// ST7735 for every command the game relies on; it pushes each frame as a
	// 240x240 window and turns the TFT controller off in between
	i80_panel(config);
	m_maincpu->portb_out().set(FUNC(generalplus_gpl951xx_game_state::pixlstar_portb_w));
}

void generalplus_gpl951xx_game_state::flufflav(machine_config &config)
{
	gpl951xx(config);
	m_genspi->set_jedec_manufacturer(0xc2);
	m_genspi->set_jedec_memtype(0x20);
	m_genspi->set_jedec_capacity(0x16);

	m_screen->set_visarea(0, 128-1, 0, 128-1);
	m_screen->set_physical_aspect(1, 1);
}

void generalplus_gpl951xx_game_state::dsgnpal(machine_config &config)
{
	gpl951xx(config);
	m_genspi->set_jedec_manufacturer(0xc2);
	m_genspi->set_jedec_memtype(0x20);
	m_genspi->set_jedec_capacity(0x17);
}

void generalplus_gpl951xx_game_state::puni(machine_config &config)
{
	dsgnpal(config);
	m_screen->set_visarea(0, 128-1, 0, 128-1);
	m_screen->set_physical_aspect(1, 1);
}

void segapet_state::segapet(machine_config &config)
{
	puni(config);
	m_maincpu->pwm_out<0>().set(FUNC(segapet_state::backlight_w));
	m_screen->set_screen_update(FUNC(segapet_state::screen_update));
}

void tamasmrt_state::tamasmrt(machine_config &config)
{
	puni(config);

	// the game reads the flash ID and only accepts 16MB parts (Macronix
	// 0xc218, GigaDevice 0xc818, Fudan 0xa118, plus 0xa117), it stops with
	// the watchdog cleared forever on any other ID
	m_genspi->set_jedec_capacity(0x18);

	m_maincpu->portc_in().set(FUNC(tamasmrt_state::portc_r));
	m_maincpu->portc_out().set(FUNC(tamasmrt_state::portc_w));
	m_maincpu->ldov50_in().set_ioport("BATTERY");
	m_maincpu->cts_in().set(FUNC(tamasmrt_state::cts_r));

	LIS3DH(config, m_accel);
	m_accel->x_in().set(FUNC(tamasmrt_state::accel_r<0>));
	m_accel->y_in().set(FUNC(tamasmrt_state::accel_r<1>));
	m_accel->z_in().set(FUNC(tamasmrt_state::accel_r<2>));
	m_accel->int1_cb().set(m_maincpu, FUNC(generalplus_gpl951xx_device::ext_w<0>));
	m_maincpu->i2c_scl().set(m_accel, FUNC(lis3dh_device::write_scl));
	m_maincpu->i2c_sda().set(m_accel, FUNC(lis3dh_device::write_sda));
	m_maincpu->i2c_sda_in().set(m_accel, FUNC(lis3dh_device::read_sda));

	TAMASMA_CARD_SLOT(config, m_card);
	m_maincpu->spi0_tx().set(m_card, FUNC(tamasma_card_slot_device::write));
	m_maincpu->spi0_rx().set(m_card, FUNC(tamasma_card_slot_device::read));

	MICROPHONE(config, "mic").front_center().add_route(0, m_micadc, 1.0);
	ADC16(config, m_micadc);
	m_maincpu->mic_in().set(m_micadc, FUNC(adc16_device::read));

	// the button reads back on IOB2 as well
	m_maincpu->pwrkey_in().set_ioport("IN1").bit(2).invert();

	config.set_default_layout(layout_tamasmrt);
}

void generalplus_gpl951xx_game_state::i80_panel(machine_config &config)
{
	// the PPU output is not shown directly, the game only powers up the PPU to
	// have the TFT controller transfer frames to the panel's own controller
	// over the i80 bus; the visible area must match the frame size the game
	// programs into the TFT controller
	ST7735(config, m_st7735);
	m_st7735->set_rotate_portrait(false);
	m_maincpu->i80_cmd_out().set(FUNC(generalplus_gpl951xx_game_state::st7735_i80_cmd));
	m_maincpu->i80_data_out().set(FUNC(generalplus_gpl951xx_game_state::st7735_i80_data));
	m_screen->set_screen_update(FUNC(generalplus_gpl951xx_game_state::st7735_screen_update));
}

void generalplus_gpl951xx_game_state::bubltea(machine_config &config)
{
	dsgnpal(config);
	m_screen->set_visarea(0, 128-1, 0, 160-1);
	m_screen->set_physical_aspect(128, 160);
	i80_panel(config);

	// the physical straw is visible through the transparent LCD, simulate it
	config.set_default_layout(layout_bubltea);
}

void pixtube_state::pixtube(machine_config &config)
{
	dsgnpal(config);
	m_screen->set_visarea(0, 128-1, 0, 128-1);
	m_screen->set_physical_aspect(1, 1);

	// the square panel's init sequence (gamma curve select 26h, B7h, F2h and
	// 15 byte E0h/E1h tables) is for an ILI9163 style controller, which matches
	// the ST7735 for every command the game relies on; the game sets a 128x160
	// window but the TFT controller only streams 128x128 frames into it
	i80_panel(config);

	// the power key also reads back on IOB2, the game powers off when idle
	m_maincpu->pwrkey_in().set_ioport("IN1").bit(2);

	m_maincpu->portc_out().set(FUNC(pixtube_state::portc_w));
	m_maincpu->spi0_tx().set(FUNC(pixtube_state::tube_spi_w));

	config.set_default_layout(layout_pixtube);
}


void generalplus_gpl951xx_game_state::bftetris(machine_config &config)
{
	fixitflx(config);

	// all games have an LCDC, but bftetris programs it manually, while other games
	// seem to take the GPL95xx output and show that directly
	m_screen->set_size(320, 262);
	m_screen->set_visarea(0, 320-1, 0, 240-1);
	m_screen->set_screen_update(FUNC(generalplus_gpl951xx_game_state::bftetris_screen_update));
}

void generalplus_gpl951xx_game_state::pink218(machine_config &config)
{
	bftetris(config);

	// check!
	m_genspi->set_jedec_manufacturer(0xc2);
	m_genspi->set_jedec_memtype(0x20);
	m_genspi->set_jedec_capacity(0x17);
}


ROM_START( fixitflx )
	ROM_REGION16_BE(0x200000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "fixitfelix_md25q16csig_c84015.bin", 0x0000, 0x200000, CRC(605c6863) SHA1(4f6cc2e8388e20eb90c6b05265273650eeea56eb) )
ROM_END

ROM_START( wiwcs )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "wwcs.img", 0x0000, 0x800000, CRC(9b86bc45) SHA1(17721c662642a257d3e0f56e351a9a80d75d9110) )

	ROM_REGION16_BE(0x400, "i2c", ROMREGION_ERASE00)
	ROM_LOAD( "witw_eeprom.bin", 0x0000, 0x400, CRC(9426350b) SHA1(c481ded8b1f61fbf2403532dabb9c0a5c2a33fa2) )
ROM_END

ROM_START( bfpacman )
	ROM_REGION16_BE(0x100000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "basicfunpacman_25q80_c84014.bin", 0x0000, 0x100000, CRC(dd39fc64) SHA1(48c0e1eb729f61b7359e1fd52b7faab56817dfe8) )
ROM_END

ROM_START( bfmpac )
	ROM_REGION16_BE(0x100000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "mspacman_25q80_c84014.bin", 0x0000, 0x100000, CRC(c0c3f8ce) SHA1(30da9b14f1a2c966167c97da9b8329f2f7f73291) )
ROM_END

ROM_START( bfdigdug )
	ROM_REGION16_BE(0x100000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "arcadeclassicsdigdug_25q80csig_c84014.bin", 0x0000, 0x100000, CRC(4030bc46) SHA1(8c086c96b9822e95c1862012786d6d6e59e0387e) )
ROM_END

ROM_START( bfgalaga )
	ROM_REGION16_BE(0x100000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "arcadeclassicsgalaga_25q80csig_c84014.bin", 0x0000, 0x100000, CRC(69982c9d) SHA1(0f8f403fefa7d8a9fdfcc04dca5a67919b662c7e) )
ROM_END

ROM_START( bfspyhnt )
	ROM_REGION16_BE(0x200000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "arcadeclassicsspyhunter_md25q16csig_c84015.bin", 0x0000, 0x200000, CRC(1f1eaabd) SHA1(1c484e0b0749123cfa1ac6d1959aefa6ed09ab20) )

	// also has a 24C04 (to store high scores?)
ROM_END

ROM_START( bftetris )
	ROM_REGION16_BE(0x200000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "arcadeclassicstetris_25q16ct_c84015.bin", 0x0000, 0x200000, CRC(a97e1bab) SHA1(400944d310d5d5fccb2c6d048d7bf0cb00da09de) )
ROM_END

ROM_START( punirune )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "25l64.ic103", 0x0000, 0x800000, CRC(97ce057d) SHA1(6244afd57990b178b4c404d6a08735b6db5348f8) )
ROM_END

ROM_START( punirunea )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "25l64.ic3", 0x0000, 0x800000, CRC(a7a9aad0) SHA1(2c81d9a831360882b79b4dab0966c828ddb5a9e3) )
ROM_END

ROM_START( punij1m )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "japan_v1pcb_mint_pink_25l6433f.ic103", 0x0000, 0x800000, CRC(b83c43f3) SHA1(f811d7ad6d28efe4f897155ca20da04168cdb975) )
ROM_END

ROM_START( punij1pu ) // different software revision to punij1m but same case style
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "japan_v1pcb_purple_25l6433f.ic103", 0x0000, 0x800000, CRC(ac6dd1f2) SHA1(00e65f272e45cc7f01f69a5d971728a9a7fdf17a) )
ROM_END

ROM_START( punij2pk )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "japan_v2pcb_pink_gpr25l64.ic103", 0x0000, 0x800000, CRC(7ae9f009) SHA1(d762634a0442ff231837f9481a1203933c070df0) )
ROM_END

ROM_START( punifrnd )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "25oh64.ic3", 0x0000, 0x800000, CRC(49e14af2) SHA1(477d1335587894793bac913c877d82dba46884d3) )
ROM_END

ROM_START( punistar )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "xm25qh64c.ic3", 0x0000, 0x800000, CRC(72f54f23) SHA1(902955764d0b61decc057eb3afaf2960cf2134c6) )
ROM_END

ROM_START( pixlstar )
	ROM_REGION16_BE(0x1000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "pixel_stars.bin", 0x0000, 0x1000000, CRC(24787fa9) SHA1(104791a1e5783e6d657c6c3b37c2120db8e6f4eb) )
ROM_END

ROM_START( kenshino )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "kenshi no michi.bin", 0x0000, 0x800000, CRC(259c8393) SHA1(5a1aa31127a188cdce1efb87d48016b49aebfd61) )
ROM_END

ROM_START( tamasmrt )
	ROM_REGION16_BE(0x1000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "tamasmart_mb_spi.bin", 0x0000, 0x1000000, CRC(d1bce309) SHA1(b17f245e1c5919584cd84e8708ed7aba25c3aced) )
ROM_END

ROM_START( tamasmrta )
	ROM_REGION16_BE(0x1000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "tamasmart_s_spi.bin", 0x0000, 0x1000000, CRC(da7296dc) SHA1(92b5f92fc06274ee886d4ce3c11dae9e40c1f219) )
ROM_END

ROM_START( teriermn )
	ROM_REGION16_BE(0x1000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "spi_terriermon.bin", 0x0000, 0x1000000, CRC(02073b42) SHA1(8d4a947cf60463e9896f941d7647359a7eac1c1e) )
ROM_END

ROM_START( flufflav )
	ROM_REGION16_BE(0x400000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "gpr25l320.u2", 0x0000, 0x400000, CRC(67bcd4cb) SHA1(5ffb140bf8e4608b5420a649aede3946923f6dac) )
ROM_END

ROM_START( pockrmsr )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "25l6433f.ic102", 0x0000, 0x800000, CRC(4b899ca1) SHA1(5e57aaa0598563c08f3b3e4f26447a3902ca51dc) )
ROM_END

ROM_START( pokgoget )
	ROM_REGION16_BE(0x2000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "mx25l25645g.u1", 0x0000, 0x2000000, CRC(a76ae22f) SHA1(3fa5eeedb3fe343a7707d76710298377b22b0681) )
ROM_END

ROM_START( pokebala )
	ROM_REGION16_BE(0x2000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "mx25l25645g.u4", 0x0000, 0x2000000, CRC(e35d434a) SHA1(74061831b25476ec8aa7dec5f9d64ff79b0db88e) )
ROM_END

ROM_START( pokeissh )
	ROM_REGION16_BE(0x2000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "mx25l25645g.u1", 0x0000, 0x2000000, CRC(1eaf3457) SHA1(a7f16ad7abfc13c67d8e50f462882a771b6777ab) )
ROM_END

ROM_START( pokemech )
	ROM_REGION16_BE(0x2000000, "spi", ROMREGION_ERASE00)
	ROM_LOAD16_WORD_SWAP( "mx25l25645g.u1", 0x0000, 0x2000000, CRC(e170dede) SHA1(4b07cfcc92e6af412ad0e5c9852b7075a15bd75c) )
ROM_END

ROM_START( smkcatch )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "gpr25l64.u2", 0x0000, 0x800000,  CRC(e2f52c4a) SHA1(f79862d27152cff8f96151c672d9762a3897a593) )
ROM_END

ROM_START( smkguras )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "gpr25l64.u3", 0x0000, 0x800000, CRC(96b61464) SHA1(59fada02e1ea983c56304b27b3f4cb1fba221cb0) )
ROM_END

ROM_START( smkgurasa ) // code is the same, some data area differs, could be different factory defaults, or user data, remove later if redundant
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "xm25qh64c.u3", 0x0000, 0x800000, CRC(2c9e82af) SHA1(8c475783eafbeaeb88d62b145758ad3487410222) )
ROM_END

ROM_START( smkgacha )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "kg25l64.u2", 0x0000, 0x800000, CRC(eb461d92) SHA1(7481e8b3f2eaa9c8d992f3d9c58c1c7e3f27b380) )
ROM_END

ROM_START( dsgnpal )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "gpr25l64.ic2", 0x0000, 0x800000, CRC(a1017ea8) SHA1(bd4b553ff71e763cd3fd726c49f5408eac3b7984) )
ROM_END

ROM_START( segapet1 )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "pink_gpr25l64.ic3", 0x0000, 0x800000, CRC(3bb709d1) SHA1(8a1b34d6cdd856685182d19b86c5cb68a006f816) )
ROM_END

ROM_START( segapet1a )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "yellow_gpr25l64.ic3", 0x0000, 0x800000, CRC(073218b8) SHA1(8501e69dc2b2cda9e4c289a14d6a16fe832e722c) )
ROM_END

ROM_START( segapet2 )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "purple_gpr25l64.ic3", 0x0000, 0x800000, CRC(a5f2cd07) SHA1(ba510b2afce3826f5153f6a606bf9d2d3b1c4399) )
ROM_END

ROM_START( segapet2a )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "orange_gpr25l64.ic3", 0x0000, 0x800000, CRC(3776c81a) SHA1(6ba67098a38e4efe7bab63ff052c98a00e1cdabd) )
ROM_END

ROM_START( segapet3 )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "pink_gpr25l64.ic3", 0x0000, 0x800000, CRC(4b60f556) SHA1(3487c7b42e1b818ac1fe3a9429320519574ca4ac) )
ROM_END

ROM_START( segapet3a )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "blue_gpr25l64.ic3", 0x0000, 0x800000, CRC(02a63c63) SHA1(54d8c1c52a30d7b2a21f69439d9ff2ef7b2a606b) )
ROM_END

ROM_START( segaptdx )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "gpr25l640.ic3", 0x0000, 0x800000, CRC(971837c5) SHA1(b0e639fbd1e2b41934a98fde8425ded84f1a8159) )
ROM_END

ROM_START( bubltea )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "gpr25l64.ic2", 0x0000, 0x800000, CRC(56549fa7) SHA1(4a03b4c69035baa48b146ecee3912a3b0672b845) )
ROM_END

ROM_START( pink218 )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASEFF )
	ROM_LOAD( "p25q64h.u2", 0x000000, 0x800000, CRC(7209e7bf) SHA1(1cc0a0b74d3f373dae18b52b3f7014d56f0d9b51) )
ROM_END

ROM_START( smkfrnd )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "gpr25l6403.u3", 0x0000, 0x800000, CRC(1a865cc2) SHA1(c7abee0b625c713f22c0ffbc923e0938e503ce55) )
ROM_END

ROM_START( chiikawa )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "chiikawa_to_issho.bin", 0x0000, 0x800000, CRC(cb65a0f6) SHA1(2c8fa2c52fbb7968c4cebfd4b7bdf9b97f31f2f3) )
ROM_END

ROM_START( pixtube )
	ROM_REGION16_BE(0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "25l64.ic104", 0x0000, 0x800000, CRC(0fb075fe) SHA1(51bf34afb92948cb3229ff97756f19704ff78ac6) )
ROM_END



void generalplus_gpl951xx_game_state::init_fif()
{
	u16 *spirom16 = (u16*)memregion("spi")->base();
	for (int i = 0; i < memregion("spi")->bytes() / 2; i++)
	{
		spirom16[i] = bitswap<16>(spirom16[i] ^ 0xdd0d,
			3, 1, 11, 9, 6, 14, 0, 2, 8, 7, 13, 15, 4, 5, 12, 10);
	}
}


void generalplus_gpl951xx_game_state::init_pink218()
{
	u16 *romdata = (u16*)memregion("spi")->base();
	int romsize = memregion("spi")->bytes();

	for (offs_t i = 0; i < romsize / 2; i++)
	{
		romdata[i] = romdata[i] ^ 0xc8a9;
		romdata[i] = bitswap<16>(romdata[i], 3,1,11,9,  6,14,0,2,  8,7,13,15,  4,5,12,10);
	}
}


} // anonymous namespace

CONS(2017, fixitflx, 0, 0, fixitflx, bfmpac,   generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Fix It Felix Jr. (mini arcade)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2018, wiwcs,    0, 0, wiwcs,    bfmpac,   generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Where in the World Is Carmen Sandiego? (handheld)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2018, bfpacman, 0, 0, bfpacman, bfmpac,   generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Pac-Man (mini arcade)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2017, bfmpac,   0, 0, bfpacman, bfmpac,   generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Ms. Pac-Man (mini arcade)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2017, bfgalaga, 0, 0, bfpacman, bfmpac,   generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Galaga (mini arcade)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2018, bfdigdug, 0, 0, bfpacman, bfmpac,   generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Dig Dug (mini arcade)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2019, bfspyhnt, 0, 0, fixitflx, bfspyhnt, generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Spy Hunter (mini arcade)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2020, bftetris, 0, 0, bftetris, bfspyhnt, generalplus_gpl951xx_game_state, init_fif, "Basic Fun", "Tetris (mini arcade)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// games below use GPL95101 series chips, which might be different but are definitely unSP2.0 chips that run from SPI directly

// unclear if colour matches, but there are multiple generations of these at least
// uses PUNIRUNZU_MAIN_V3 pcb
CONS(2021, punirune,  0,        0, puni, puni, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Punirunes (PUNIRUNZU_MAIN_V3, pastel blue, Europe)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// looks similar to above, but has HXR-1 instead of the usual markings on the PCB
CONS(2021, punirunea, punirune, 0, puni, punirunea, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Punirunes (HXR-1 PCB)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// the case on these looks like the European release, including English title logo.  CPU is a glob, PUNIRUNZU_MAIN_DICE_V1 on PCB
CONS(2021, punij1m,  punirune, 0, puni, puni, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Punirunes (PUNIRUNZU_MAIN_DICE_V1, mint/pink, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2021, punij1pu, punirune, 0, puni, puni, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Punirunes (PUNIRUNZU_MAIN_DICE_V1, purple, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// the case on these is similar to the above, but the text is in Japanese, uses PUNIRUNZU_MAIN_V2 on pcb
CONS(2021, punij2pk, punirune, 0, puni, puni, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Punirunes (PUNIRUNZU_MAIN_V2, pink, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// has a link feature
CONS(2021, punifrnd, 0,        0, puni, punifrnd, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Punirunes Punitomo Tsuushin (hot pink, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

CONS(2021, punistar, 0,        0, puni, puni, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Punirunes Punistarz (pink, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

CONS(2020, pixlstar, 0,        0, pixlstar, pixlstar, generalplus_gpl951xx_game_state, empty_init, "Skyrocket Toys", "Pixel Stars Dreamhouse", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

CONS(2022, kenshino, 0,        0, puni, base, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Kenshi No Michi (Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

CONS(2021, tamasmrt,  0,        0, tamasmrt, tamasmrt, tamasmrt_state, empty_init, "Bandai", "Tamagotchi Smart (Japan, set 1)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS(2021, tamasmrta, tamasmrt, 0, tamasmrt, tamasmrt, tamasmrt_state, empty_init, "Bandai", "Tamagotchi Smart (Japan, set 2)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

CONS(2021, teriermn,  0,        0, puni, base, generalplus_gpl951xx_game_state, empty_init, "Bandai", "Terriermon (Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)


// 'Poo' emoji shaped item, comes in multiple colours, has a solder pad which might change between units
// this was dumped from the 'Lavender' unit
CONS(2021, flufflav, 0,        0, flufflav, bubltea, generalplus_gpl951xx_game_state, empty_init, "Happinet", "Fuwatcho Uncho Fuwa Fuwa (lavender, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// available in 2 colours, ROM confirmed to be the same on both
CONS(2021, pockrmsr,  0,        0, puni, pockrmsr, generalplus_gpl951xx_game_state, empty_init, "Bandai", "Pocket Room - Sanrio Characters (Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// Pocket Monsters ガチッとゲットだぜ! モンスターボールゴー! - Pocket Monsters is printed on the inner shell, but not the box?
CONS(2021, pokgoget, 0,        0, pokeball, pokeball, pokeball_state, empty_init, "Takara Tomy", "Gachitto Get da ze! Monster Ball Go! (210406, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
// ガチッとゲットだぜ! モンスターボール
CONS(2021, pokebala, 0,        0, pokeball, pokeball, pokeball_state, empty_init, "Takara Tomy", "Gachitto Get da ze! Monster Ball (Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
// ポケモンといっしょ！モンスターボール
CONS(2021, pokeissh, 0,        0, pokeissh, pokeball, pokeball_state, empty_init, "Takara Tomy", u8"Pokémon to Issho! Monster Ball (Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
// めちゃナゲ! モンスターボール
CONS(2021, pokemech, 0,        0, poke, pokemech, generalplus_gpl951xx_game_state, empty_init, "Takara Tomy", "Mecha Nage! Monster Ball (Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// 2020 (device) / 2021 (box) version of Sumikko Gurashi a cloud shaped device
// Sumikko Gurashi - Sumikko Catch (すみっコぐらし すみっコキャッチ)
CONS( 2021, smkcatch, 0, 0, puni, bfmpac, generalplus_gpl951xx_game_state, empty_init,  "San-X / Tomy", "Sumikko Gurashi - Sumikko Catch (Japan)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
// or Sumikko Gurashi - Sumikko Catch DX (すみっコぐらし すみっコキャッチDX) = Sumikko Catch with pouch and strap

// is there a subtitle for this one? it's different to the others
CONS( 201?, smkguras,  0,        0, puni, bubltea, generalplus_gpl951xx_game_state, empty_init,  "San-X / Tomy", "Sumikko Gurashi DX (Japan, set 1)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
CONS( 201?, smkgurasa, smkguras, 0, puni, bubltea, generalplus_gpl951xx_game_state, empty_init,  "San-X / Tomy", "Sumikko Gurashi DX (Japan, set 2)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

CONS( 2021, smkgacha,  0,        0, puni, bubltea, generalplus_gpl951xx_game_state, empty_init,  "San-X / Tomy", "Sumikko Gacha (Japan)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// there seem to be different versions of this available, is the software the same?
CONS( 201?, dsgnpal, 0, 0, dsgnpal, dsgnpal, generalplus_gpl951xx_game_state, empty_init,  "Tomy", "Kiratto Pri-Chan Design Palette (Japan)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING | ROT270 )

// these have different version numbers (coming from the user/config area?) correlating to the colour of the device, even if the code the same
CONS( 2018, segapet1,  0,        0, segapet, segapet1, segapet_state, empty_init, "Sega Toys", "Mocchiri Pet Mocchimaruzu (180615B P)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS( 2018, segapet1a, segapet1, 0, segapet, segapet1, segapet_state, empty_init, "Sega Toys", "Mocchiri Pet Mocchimaruzu (180615B Y)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// DX version of the first game, 2020 on box, updated fabric cover, still has 2018 on case, newer code revision
CONS( 2020, segaptdx,  0,        0, segapet, segapet1, segapet_state, empty_init, "Sega Toys", "Mocchiri Pet Mocchimaruzu DX (190313A P)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// also もっちりペット もっちまるず
CONS( 2019, segapet2,  0,        0, segapet, segapet2, segapet_state, empty_init, "Sega Toys", "Mocchiri Pet Mocchimaruzu (2019 version, purple)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS( 2019, segapet2a, segapet2, 0, segapet, segapet2, segapet_state, empty_init, "Sega Toys", "Mocchiri Pet Mocchimaruzu (2019 version, orange)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// these ones have ears that fold shut as extra controls, and a more fluffy cover
// もっちふわペット もっちまるず
CONS( 2020, segapet3,  0,        0, segapet, segapet3, segapet_state, empty_init, "Sega Toys", "Mocchifuwa Pet Mocchimaruzu (set 1)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)
CONS( 2020, segapet3a, segapet3, 0, segapet, segapet3, segapet_state, empty_init, "Sega Toys", "Mocchifuwa Pet Mocchimaruzu (set 2)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)


// まぜまぜミックス！ぷにタピちゃん
CONS( 201?, bubltea,   0,        0, bubltea, bubltea, generalplus_gpl951xx_game_state, empty_init, "Bandai", "Mazemaze Mix! Puni Tapi-chan (Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND)

// this one has 2 checksums in service mode (like the generalplus_gp3x_unknown.cpp sets) but one is 00000000 and there is only a single ROM
// BL-519-V1.2 20220822 on PCB
CONS( 2022, pink218,      0,       0,      pink218,   bfspyhnt, generalplus_gpl951xx_game_state, init_pink218, "<unknown>", "218-in-1 Handheld Game (pink)", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )

CONS( 2022, smkfrnd,      0,       0,      puni,   smkfrnd,  generalplus_gpl951xx_game_state, empty_init, "Tomy", "Sumikko Gurashi: Sumikko Friend", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )

CONS( 2022, chiikawa,     0,       0,      puni,   smkfrnd,  generalplus_gpl951xx_game_state, empty_init, "Bandai", "Chiikawa to Issho (Japan)", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )

CONS( 2026, pixtube,      0,       0,      pixtube, pixtube, pixtube_state,                   empty_init, "Takara Tomy", "PixTube (clear purple, Japan)", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND )
