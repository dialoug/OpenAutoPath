#pragma once

#include "manufacturing/job/MachiningJob.h"
#include <cstddef>
#include <filesystem>
#include <optional>
#include <set>

namespace oap::worker {

// Private to the server's model directory and the worker build. Entries contain
// the executable motion stream used by stock simulation and replay.
class ProfileSimulationCache {
public:
    ProfileSimulationCache(const std::filesystem::path& modelDirectory, const std::filesystem::path& executable);
    std::optional<toolpath::ProfileToolpathOperation> load(
        const manufacturing::MachiningJob& job, const manufacturing::ProfileOperationDefinition& definition);
    void store(const manufacturing::MachiningJob& job) const;
    std::size_t reused() const { return hits_.size(); }
    bool enabled() const { return !buildHash_.empty(); }

private:
    std::filesystem::path directory_;
    std::string buildHash_;
    std::set<std::string> hits_;
};
}
