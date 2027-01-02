// license:BSD-3-Clause
// copyright-holders:keroism
/***************************************************************************

    Nyquest N55P243 24 channel LED driver

    There's no public data sheet, this is based on how the program of bitzeehp
    uses it. Registers with a question mark are only known to be written.

    The first byte after the chip select has the register in bits 0-6 and is
    a write if bit 7 is set. The bytes that follow go to the register and those
    after it.

    00-02  level of the outputs when used as general purpose pins
    04-06  enables the outputs, those not enabled are inputs
    0c-0e  level of the pins
    40-42  ? set to ff
    45     ? set to 01
    4a-4d  written with ff to select one of the chips on the bus; the others
           ignore everything but these until they are selected themselves
    4f     ? set to 00 before setting up the chips
    50-67  duty of the outputs
    78-7a  enables the PWM of the outputs
    7d-7e  ? set to 55 05

    An LED between an input and the supply pulls it up, which is how a program
    can tell that everything is connected.

***************************************************************************/

#include "emu.h"
#include "n55p243.h"

#define LOG_REG (1U << 1)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(N55P243, n55p243_device, "n55p243", "Nyquest N55P243 LED driver")

namespace {

enum : u8
{
	REG_DATA         = 0x00,
	REG_ENABLE       = 0x04,
	REG_INPUT        = 0x0c,
	REG_SELECT_FIRST = 0x4a,
	REG_SELECT_LAST  = 0x4d,
	REG_DUTY         = 0x50,
	REG_PWM_ENABLE   = 0x78
};

} // anonymous namespace


n55p243_device::n55p243_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	device_t(mconfig, N55P243, tag, owner, clock),
	m_output_cb(*this),
	m_update_cb(*this),
	m_enable_cb(*this),
	m_select_register(REG_SELECT_FIRST)
{
}

void n55p243_device::device_start()
{
	std::fill(std::begin(m_level), std::end(m_level), 0);
	m_enable = 0;

	save_item(NAME(m_regs));
	save_item(NAME(m_level));
	save_item(NAME(m_enable));
	save_item(NAME(m_state));
	save_item(NAME(m_pointer));
	save_item(NAME(m_out));
	save_item(NAME(m_selected));
}

void n55p243_device::device_reset()
{
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	m_state = STATE_IDLE;
	m_pointer = 0;
	m_out = 0xff;
	m_selected = false;

	update_outputs(0, OUTPUTS);
	update_enable();
}

void n55p243_device::update_enable()
{
	u8 const enable = (m_regs[REG_PWM_ENABLE] | m_regs[REG_PWM_ENABLE + 1] | m_regs[REG_PWM_ENABLE + 2]) ? 1 : 0;
	if (enable != m_enable)
	{
		m_enable = enable;
		m_enable_cb(enable);
	}
}

void n55p243_device::update_outputs(unsigned first, unsigned count)
{
	for (unsigned i = first; i < first + count; i++)
	{
		unsigned const reg = i >> 3;
		bool const enabled = BIT(m_regs[REG_ENABLE + reg] & m_regs[REG_PWM_ENABLE + reg], i & 7);
		u8 const level = enabled ? m_regs[REG_DUTY + i] : 0;
		if (level != m_level[i])
		{
			m_level[i] = level;
			m_output_cb(i, level);
		}
	}
}

void n55p243_device::cs_w(int state)
{
	if (state)
		m_state = STATE_IDLE;
	else if (m_state == STATE_IDLE)
		m_state = STATE_COMMAND;
	m_out = 0xff;
}

void n55p243_device::write(u8 data)
{
	switch (m_state)
	{
	case STATE_COMMAND:
		m_pointer = data & 0x7f;
		m_state = BIT(data, 7) ? STATE_WRITE : STATE_READ;
		break;

	case STATE_WRITE:
		write_reg(m_pointer, data);
		m_pointer = (m_pointer + 1) & 0x7f;
		break;

	case STATE_READ:
		m_out = m_selected ? read_reg(m_pointer) : 0xff;
		m_pointer = (m_pointer + 1) & 0x7f;
		break;
	}
}

u8 n55p243_device::read_reg(u8 reg) const
{
	// a pin is only low while it is driven that way
	if ((reg >= REG_INPUT) && (reg < REG_INPUT + 3))
		return ~(m_regs[REG_ENABLE + reg - REG_INPUT] & ~m_regs[REG_DATA + reg - REG_INPUT]);

	return m_regs[reg];
}

void n55p243_device::write_reg(u8 reg, u8 data)
{
	if ((reg >= REG_SELECT_FIRST) && (reg <= REG_SELECT_LAST))
		m_selected = (reg == m_select_register) && (data == 0xff);

	if (!m_selected)
		return;

	if (m_regs[reg] != data)
		LOGMASKED(LOG_REG, "%s: register %02x = %02x\n", machine().describe_context(), reg, data);
	m_regs[reg] = data;

	if ((reg >= REG_DUTY) && (reg < REG_DUTY + OUTPUTS))
	{
		update_outputs(reg - REG_DUTY, 1);
		if (reg == REG_DUTY + OUTPUTS - 1)
			m_update_cb(1);
	}
	else if ((reg >= REG_ENABLE) && (reg < REG_ENABLE + 3))
		update_outputs((reg - REG_ENABLE) * 8, 8);
	else if ((reg >= REG_PWM_ENABLE) && (reg < REG_PWM_ENABLE + 3))
	{
		update_enable();
		update_outputs((reg - REG_PWM_ENABLE) * 8, 8);
	}
}
