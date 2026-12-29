// license:BSD-3-Clause
// copyright-holders:keroism
#ifndef MAME_MACHINE_RADIO_LINK_H
#define MAME_MACHINE_RADIO_LINK_H

#pragma once

#include <memory>


class radio_link_device : public device_t
{
public:
	using packet_delegate = device_delegate<void (u8 const *data, u32 length)>;

	radio_link_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);
	virtual ~radio_link_device();

	template <typename... T> void set_receive_callback(T &&... args) { m_receive_cb.set(std::forward<T>(args)...); }

	void send(u8 const *data, u32 length);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_stop() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

private:
	class context;

	TIMER_CALLBACK_MEMBER(poll);

	void open() ATTR_COLD;
	void start_polling() ATTR_COLD;
	void discard();

	packet_delegate m_receive_cb;
	std::unique_ptr<context> m_context;
	emu_timer *m_poll_timer;
};

DECLARE_DEVICE_TYPE(RADIO_LINK, radio_link_device)

#endif // MAME_MACHINE_RADIO_LINK_H
