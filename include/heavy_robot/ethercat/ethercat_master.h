/* SPDX-License-Identifier: Apache-2.0 */

/*
 * IgH master ownership: topology validation, PDO/SM configuration, domain
 * registration and activation. Everything below this layer works with the
 * resulting byte offsets instead of IgH objects.
 */

#ifndef HEAVY_ROBOT_ETHERCAT_MASTER_H_
#define HEAVY_ROBOT_ETHERCAT_MASTER_H_

#include <array>
#include <cstddef>
#include <cstdint>

#include <ecrt.h>

#include "heavy_robot/config/config.h"
#include "heavy_robot/ethercat/profile.h"
#include "heavy_robot/ethercat/topology.h"

namespace hr {

class EcatMaster {
public:
	struct SlaveRuntime 
	{
		const SlaveInstance* instance = nullptr;
		ec_slave_config_t* config = nullptr;
		unsigned int rx_offset = 0U;
		unsigned int tx_offset = 0U;
		std::uint32_t motor_count = 0U; /* active slots on this board */
		ec_slave_config_state_t state{};
	};

	EcatMaster(const Options& options, const SlaveInstance* topology,std::size_t count);
	~EcatMaster();

	EcatMaster(const EcatMaster&) = delete;
	EcatMaster& operator=(const EcatMaster&) = delete;

	/* Validates profiles and computes each slave's active motor count. */
	bool InitRuntime();

	/* Requests the master, configures PDOs and activates the bus. */
	bool Configure();

	std::uint8_t* domain_data() const { return domain_data_; }
	ec_master_t* master() const { return master_; }
	ec_domain_t* domain() const { return domain_; }
	std::size_t slave_count() const { return runtime_count_; }

	/* Number of slaves currently responding on the bus (scan result). */
	unsigned int RespondingSlaves() const;

	SlaveRuntime& runtime(std::size_t index) { return runtime_[index]; }
	const SlaveRuntime& runtime(std::size_t index) const
	{
		return runtime_[index];
	}
	const SlaveInstance& instance(std::size_t index) const
	{
		return *runtime_[index].instance;
	}

private:
	static constexpr std::size_t kMaxEntries = kMaxPdoEntries;

	const Options& options_;
	const SlaveInstance* topology_;
	std::size_t topology_count_ = 0U;
	std::size_t runtime_count_ = 0U;

	ec_master_t* master_ = nullptr;
	ec_domain_t* domain_ = nullptr;
	std::uint8_t* domain_data_ = nullptr;

	std::array<SlaveRuntime, kMaxSlaves> runtime_{};

	std::array<std::array<ec_pdo_entry_info_t, kMaxEntries>, kMaxSlaves>rx_entries_{};
	std::array<std::array<ec_pdo_entry_info_t, kMaxEntries>, kMaxSlaves>tx_entries_{};
	std::array<ec_pdo_info_t, kMaxSlaves> rx_pdo_{};
	std::array<ec_pdo_info_t, kMaxSlaves> tx_pdo_{};
	std::array<std::array<ec_sync_info_t, 5U>, kMaxSlaves> sync_managers_{};
	std::array<ec_pdo_entry_reg_t, kMaxSlaves * 2U + 1U> registers_{};
};

} // namespace hr

#endif // HEAVY_ROBOT_ETHERCAT_MASTER_H_
