/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/ethercat/ethercat_master.h"

#include <algorithm>
#include <cstdio>

namespace hr {

EcatMaster::EcatMaster(const Options& options,const SlaveInstance* topology, std::size_t count)
	: options_(options), topology_(topology), topology_count_(count)
{
}

EcatMaster::~EcatMaster()
{
	if (master_ != nullptr) {
		ecrt_release_master(master_);
		master_ = nullptr;
	}
}

bool EcatMaster::InitRuntime()
{
	if (topology_ == nullptr || topology_count_ == 0U ||
	    topology_count_ > kMaxSlaves) {
		std::fprintf(stderr, "Invalid topology table\n");
		return false;
	}
	runtime_count_ = topology_count_;

	for (std::size_t i = 0U; i < runtime_count_; ++i) {
		const SlaveInstance& instance = topology_[i];
		const ProductProfile* profile = instance.profile;

		constexpr std::size_t kEntryBytes = kPdoEntryBits / 8U;

		if (profile == nullptr || profile->rx_bytes == 0U ||
		    profile->rx_bytes > kMaxPdoBytes ||
		    profile->rx_bytes % kEntryBytes != 0U ||
		    profile->tx_bytes == 0U ||
		    profile->tx_bytes > kMaxPdoBytes ||
		    profile->tx_bytes % kEntryBytes != 0U) {
			std::fprintf(stderr, "Slave %s has an invalid profile\n",
				     instance.name != nullptr ? instance.name
							      : "?");
			return false;
		}

		unsigned int requested = options_.motor_count;
		if (instance.motor_count != 0U &&
		    instance.motor_count < requested) {
			requested = instance.motor_count;
		}
		const std::size_t available = std::min<std::size_t>(
			wire::kMaxMotorSlots, instance.binding_count);

		runtime_[i].instance = &instance;
		runtime_[i].motor_count = static_cast<std::uint32_t>(
			std::min<std::size_t>(requested, available));
	}
	return true;
}

unsigned int EcatMaster::RespondingSlaves() const
{
	ec_master_state_t state{};

	if (master_ == nullptr ||
	    ecrt_master_state(master_, &state) != 0) {
		return 0U;
	}
	return state.slaves_responding;
}

bool EcatMaster::Configure()
{
	master_ = ecrt_request_master(0U);
	if (master_ == nullptr) {
		std::fprintf(stderr,
			     "ecrt_request_master failed: is the ethercat service running?\n");
		return false;
	}

	/*
	 * Refuse to activate an empty bus. IgH would allow it, but a robot
	 * master must have the physical slaves present before it starts
	 * exchanging process data.
	 */
	ec_master_state_t bus_state{};
	ecrt_master_state(master_, &bus_state);
	if (bus_state.slaves_responding < runtime_count_) {
		std::fprintf(
			stderr,
			"Only %u EtherCAT slave(s) responding, expected at least %zu; "
			"refusing to activate\n",
			bus_state.slaves_responding, runtime_count_);
		return false;
	}

	domain_ = ecrt_master_create_domain(master_);
	if (domain_ == nullptr) {
		std::fprintf(stderr, "ecrt_master_create_domain failed\n");
		return false;
	}

	for (std::size_t s = 0U; s < runtime_count_; ++s) {
		const SlaveInstance& instance = *runtime_[s].instance;
		const ProductProfile& profile = *instance.profile;
		constexpr unsigned int kEntryBits =
			static_cast<unsigned int>(kPdoEntryBits);
		constexpr unsigned int kEntryBytes = kEntryBits / 8U;
		const unsigned int rx_entry_count =
			profile.rx_bytes / kEntryBytes;
		const unsigned int tx_entry_count =
			profile.tx_bytes / kEntryBytes;

		if (rx_entry_count > kMaxEntries ||
		    tx_entry_count > kMaxEntries) {
			std::fprintf(stderr, "Slave %s has too many PDO entries\n",
				     instance.name);
			return false;
		}
		for (unsigned int i = 0U; i < rx_entry_count; ++i) {
			rx_entries_[s][i] = ec_pdo_entry_info_t{
				profile.rx_object_index,
				static_cast<std::uint8_t>(i + 1U), kEntryBits};
		}
		for (unsigned int i = 0U; i < tx_entry_count; ++i) {
			tx_entries_[s][i] = ec_pdo_entry_info_t{
				profile.tx_object_index,
				static_cast<std::uint8_t>(i + 1U), kEntryBits};
		}
		rx_pdo_[s] = ec_pdo_info_t{profile.rx_pdo_index,
					   rx_entry_count, rx_entries_[s].data()};
		tx_pdo_[s] = ec_pdo_info_t{profile.tx_pdo_index,
					   tx_entry_count, tx_entries_[s].data()};

		sync_managers_[s][0] = ec_sync_info_t{
			0U, EC_DIR_OUTPUT, 0U, nullptr, EC_WD_DISABLE};
		sync_managers_[s][1] = ec_sync_info_t{
			1U, EC_DIR_INPUT, 0U, nullptr, EC_WD_DISABLE};
		sync_managers_[s][2] = ec_sync_info_t{
			profile.rx_sync_index, EC_DIR_OUTPUT, 1U, &rx_pdo_[s],
			EC_WD_ENABLE};
		sync_managers_[s][3] = ec_sync_info_t{
			profile.tx_sync_index, EC_DIR_INPUT, 1U, &tx_pdo_[s],
			EC_WD_DISABLE};
		sync_managers_[s][4] = ec_sync_info_t{
			0xFFU, EC_DIR_INVALID, 0U, nullptr, EC_WD_DEFAULT};

		runtime_[s].config = ecrt_master_slave_config(
			master_, instance.alias, instance.position,
			profile.vendor_id, profile.product_code);
		if (runtime_[s].config == nullptr) {
			std::fprintf(stderr,
				     "ecrt_master_slave_config failed for %s\n",
				     instance.name);
			return false;
		}
		if (ecrt_slave_config_pdos(runtime_[s].config, EC_END,
					   sync_managers_[s].data()) != 0) {
			std::fprintf(stderr,
				     "ecrt_slave_config_pdos failed for %s\n",
				     instance.name);
			return false;
		}

		/*
		 * The FMMU maps each whole sync manager, so one entry per
		 * direction exposes the full process image of that direction.
		 */
		registers_[s * 2U] = ec_pdo_entry_reg_t{
			instance.alias,
			instance.position,
			profile.vendor_id,
			profile.product_code,
			profile.rx_object_index,
			1U,
			&runtime_[s].rx_offset,
			nullptr};
		registers_[s * 2U + 1U] = ec_pdo_entry_reg_t{
			instance.alias,
			instance.position,
			profile.vendor_id,
			profile.product_code,
			profile.tx_object_index,
			1U,
			&runtime_[s].tx_offset,
			nullptr};
	}
	registers_[runtime_count_ * 2U] = ec_pdo_entry_reg_t{};

	if (ecrt_domain_reg_pdo_entry_list(domain_, registers_.data()) != 0) {
		std::fprintf(stderr, "ecrt_domain_reg_pdo_entry_list failed\n");
		return false;
	}

	/* SM-synchronous mode: no ecrt_slave_config_dc(), DC stays off. */
	if (ecrt_master_activate(master_) != 0) {
		std::fprintf(stderr, "ecrt_master_activate failed\n");
		return false;
	}
	domain_data_ = ecrt_domain_data(domain_);
	if (domain_data_ == nullptr) {
		std::fprintf(stderr, "ecrt_domain_data failed\n");
		return false;
	}
	return true;
}

} // namespace hr
