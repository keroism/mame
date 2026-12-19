// license:BSD-3-Clause
// copyright-holders:keroism

#ifndef MAME_HANDHELD_TAMASMA_CARD_H
#define MAME_HANDHELD_TAMASMA_CARD_H

#pragma once

#include "imagedev/cartrom.h"

#include <bit>
#include <vector>


class tamasma_card_slot_device : public device_t, public device_rom_image_interface
{
public:
	tamasma_card_slot_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// device_image_interface implementation
	virtual std::pair<std::error_condition, std::string> call_load() override;
	virtual void call_unload() override;
	virtual bool is_reset_on_load() const noexcept override { return false; }
	virtual const char *image_interface() const noexcept override { return "tamasma_card"; }
	virtual const char *file_extensions() const noexcept override { return "bin"; }
	virtual const char *image_type_name() const noexcept override { return "card"; }
	virtual const char *image_brief_type_name() const noexcept override { return "card"; }

	// the card's supply, from the slot's power switch
	void power_w(int state);

	// the card's SPI flash: chip select is active low, and read gives the
	// byte shifted out by the next transfer
	void cs_w(int state);
	u8 read();
	void write(u8 data);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;

private:
	void reset_flash();
	void start_command(u8 data);
	void finish_command();

	// the JEDEC capacity code, log2 of the size as Macronix numbers it
	u8 capacity_code() const { return std::countr_zero(m_data.size()); }

	std::vector<u8> m_data;
	bool m_dirty;

	u8 m_page[256];
	bool m_powered;
	bool m_selected;
	bool m_deep_power_down;
	u8 m_status;
	u8 m_command;
	u8 m_step;
	u32 m_addr;
	u16 m_page_count;
	u8 m_out;
};

DECLARE_DEVICE_TYPE(TAMASMA_CARD_SLOT, tamasma_card_slot_device)

#endif // MAME_HANDHELD_TAMASMA_CARD_H
