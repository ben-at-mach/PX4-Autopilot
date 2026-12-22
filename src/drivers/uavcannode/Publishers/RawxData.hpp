/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
#pragma once

#include "UavcanPublisherBase.hpp"
#include "../allocator.hpp"

#include <lib/drivers/device/Device.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/sensor_gnss_rawx.h>
#include <uavcan/equipment/gnss/Rawx.hpp>

namespace uavcannode
{

class RawxPub :
	public UavcanPublisherBase,
	public uORB::SubscriptionCallbackWorkItem,
	private uavcan::Publisher<uavcan::equipment::gnss::Rawx>
{
public:
	using Message = uavcan::equipment::gnss::Rawx;

	RawxPub(px4::WorkItem *work_item, uavcan::INode &node, const uavcan_node::Allocator &allocator) :
		UavcanPublisherBase(Message::DefaultDataTypeID),
		uORB::SubscriptionCallbackWorkItem(work_item, ORB_ID(sensor_gnss_rawx)),
		uavcan::Publisher<Message>(node),
		_node(node),
		_allocator(allocator)
	{
		this->setPriority(uavcan::TransferPriority::NumericallyMax);
	}

	~RawxPub() override
	{
		uORB::SubscriptionCallbackWorkItem::unregisterCallback();
	}

	void PrintInfo() override
	{
		if (uORB::SubscriptionCallbackWorkItem::advertised()) {
			printf("\tsensor_gnss_rawx -> %s:%d\n", Message::getDataTypeFullName(), id());
		}
	}

	static bool makeBatch(const sensor_gnss_rawx_s &report, uint16_t first, Message &batch)
	{
		if (report.version != 1 || report.num_meas > sensor_gnss_rawx_s::MAX_MEASUREMENTS
		    || first > report.num_meas || (first == report.num_meas && first != 0)) {
			return false;
		}

		batch.epoch_id = report.epoch_id;
		batch.rcv_tow = report.rcv_tow;
		batch.week = report.week;
		batch.leap_s = report.leap_s;
		batch.num_meas = report.num_meas;
		batch.rec_stat = report.rec_stat;
		batch.version = report.version;
		batch.reserved1[0] = report.reserved1[0];
		batch.reserved1[1] = report.reserved1[1];
		batch.first_observation = static_cast<uint8_t>(first);
		batch.observations.clear();

		for (uint16_t i = first; i < report.num_meas && batch.observations.size() < batch.observations.capacity(); ++i) {
			uavcan::equipment::gnss::RawxObservation observation{};
			observation.pr_mes = report.pr_mes[i];
			observation.cp_mes = report.cp_mes[i];
			observation.do_mes = report.do_mes[i];
			observation.gnss_id = report.gnss_id[i];
			observation.sv_id = report.sv_id[i];
			observation.sig_id = report.sig_id[i];
			observation.freq_id = report.freq_id[i];
			observation.locktime = report.locktime[i];
			observation.cno = report.cno[i];
			observation.pr_stdev = report.pr_stdev[i];
			observation.cp_stdev = report.cp_stdev[i];
			observation.do_stdev = report.do_stdev[i];
			observation.trk_stat = report.trk_stat[i];
			observation.reserved = report.reserved2[i];
			batch.observations.push_back(observation);
		}

		return true;
	}

	void BroadcastAnyUpdates() override
	{
		uORB::SubscriptionCallbackWorkItem::registerCallback();

		if (_node.getNodeID().get() == 0) {
			return;
		}

		if (!_pending) {
			if (!uORB::SubscriptionCallbackWorkItem::update(&_report)) {
				return;
			}

			union device::Device::DeviceId device_id;

			device_id.devid = _report.device_id;

			if (_report.version != 1
			    || device_id.devid_s.bus_type == device::Device::DeviceBusType::DeviceBusType_UAVCAN) {
				return;
			}

			_next_observation = 0;
			_pending = true;
		}

		if (_allocator.getNumAllocatedBlocks() + FramesPerBatch > MaxPoolBlocksInUse) {
			return;
		}

		Message batch{};

		if (!makeBatch(_report, _next_observation, batch)
		    || uavcan::Publisher<Message>::broadcast(batch) < 0) {
			_pending = false;
			return;
		}

		_next_observation += static_cast<uint16_t>(batch.observations.size());
		_pending = _next_observation < _report.num_meas;
	}

private:
	// Conservative bound including the transfer CRC and a possible array-length field.
	static constexpr unsigned FramesPerBatch = (((Message::MaxBitLen + 7U) / 8U) + 2U + 6U) / 7U;
	static constexpr unsigned MaxPoolBlocksInUse = 60;
	static_assert(FramesPerBatch <= MaxPoolBlocksInUse, "RAWX batch exceeds the CAN pool budget");

	uavcan::INode &_node;
	const uavcan_node::Allocator &_allocator;
	sensor_gnss_rawx_s _report{};
	uint16_t _next_observation{0};
	bool _pending{false};
};

} // namespace uavcannode
