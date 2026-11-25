#include "ProfileSimulationCache.h"
#include "analysis/ContentHash.h"
#include "manufacturing/job/MachiningJobStorage.h"
#include "support/Files.h"
#include "support/Json.h"
#include "support/Utf8Path.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace oap::worker {
namespace {
using namespace manufacturing;
using namespace toolpath;

// Native binary is confined to one executable hash. No OCCT objects, pointers
// or compiler padding are persisted. Oversized entries use ordinary rebuilding.
struct MoveRecord {
    std::array<double, 7> geometry;
    std::array<std::int32_t, 6> fields;
};
static_assert(sizeof(MoveRecord) == 80 && std::is_trivially_copyable_v<MoveRecord>);
constexpr size_t maxBytes = 128 * 1024 * 1024;
constexpr size_t hashSize = 64;

MoveRecord record(const ToolpathMove& m)
{
    return {{m.from.X(), m.from.Y(), m.from.Z(), m.to.X(), m.to.Y(), m.to.Z(), m.feed},
            {int(m.type), int(m.intent), m.loopSequence, m.depthIndex, m.ring, 0}};
}

std::string cacheKey(const std::string& buildHash, const MachiningJob& job, const ProfileOperationDefinition& op)
{
    const auto* setup = job.setupById(op.setupId);
    const auto* controller = job.toolControllerById(op.toolControllerId);
    if (!setup || !controller) return {};
    const auto& source = job.definition();
    MachiningJobDefinition inputs;
    inputs.part = source.part;
    inputs.stock = source.stock;
    inputs.collisionScene = source.collisionScene;
    inputs.profileParameters = source.profileParameters;
    inputs.setups = {*setup};
    inputs.toolControllers = {*controller};
    inputs.profileOperations = {op};
    auto& selected = inputs.profileOperations.front();
    selected.inputFingerprint.clear(); // derived, and may come from an imported document
    selected.sequence = 0;
    return sha256Hex(buildHash + MachiningJobStorage::profileExecutionFingerprint(inputs));
}

bool encode(const ProfileToolpathOperation& op, const std::string& key, std::string& bytes)
{
    const auto& c = op.contour;
    if (!c.ok || c.cancelled || c.evaluationOnly || c.moves.empty() ||
        c.moves.size() != c.primitives.size() || c.moves.size() > maxBytes / sizeof(MoveRecord))
        return false;
    JsonObject meta{{"key", key}, {"x", op.outwardToolAxis.X()}, {"y", op.outwardToolAxis.Y()},
                    {"z", op.outwardToolAxis.Z()}, {"warning", c.warning}, {"rest", c.restMachining},
                    {"noRest", c.noRestMaterial}, {"layers", c.depthLayerCount}, {"rings", c.radialPassCount},
                    {"radius", c.toolRadius}, {"stepOver", c.radialStepOver}, {"offset", c.finalOffset},
                    {"safe", c.safeHeightOffset}, {"clearance", c.clearanceHeightOffset}};
    bytes = JsonDocument(meta).toJson(JsonDocument::Compact) + "\n";
    const auto size = bytes.size() + c.moves.size() * sizeof(MoveRecord) + hashSize;
    if (size > maxBytes) return false;
    bytes.reserve(size);
    for (size_t i = 0; i < c.moves.size(); ++i) {
        const auto& p = c.primitives[i];
        const auto& m = c.moves[i];
        const auto data = record(m);
        const auto linear = record(p.linear);
        // Built-in profiles produce one linear primitive per move. Future
        // algorithms with arcs or alternate fallbacks must rebuild until supported.
        if (p.type != ToolpathPrimitiveType::Linear || !p.fallbackMoves.empty() ||
            data.fields != linear.fields || data.geometry != linear.geometry ||
            p.context.loopSequence != m.loopSequence || p.context.depthIndex != m.depthIndex ||
            p.context.ring != m.ring || p.context.intent != m.intent)
            return false;
        bytes.append(reinterpret_cast<const char*>(&data), sizeof(data));
    }
    bytes += sha256Hex(bytes);
    return true;
}
}

ProfileSimulationCache::ProfileSimulationCache(const std::filesystem::path& modelDirectory,
                                               const std::filesystem::path& executable)
    : directory_(modelDirectory / "profile-paths")
{
    if (!executable.empty()) sha256FileHex(pathUtf8(executable), buildHash_);
}

std::optional<toolpath::ProfileToolpathOperation> ProfileSimulationCache::load(
    const MachiningJob& job, const ProfileOperationDefinition& def)
{
    if (!enabled()) return std::nullopt;
    const auto key = cacheKey(buildHash_, job, def);
    std::string bytes;
    if (key.empty() || !readFile(pathUtf8(directory_ / key), bytes, nullptr, maxBytes) ||
        bytes.size() <= hashSize) return std::nullopt;
    const std::string_view file(bytes);
    const auto payload = file.substr(0, file.size() - hashSize);
    if (sha256Hex(payload) != file.substr(payload.size())) return std::nullopt;
    const auto split = payload.find('\n');
    if (split == payload.npos) return std::nullopt;
    const auto meta = JsonDocument::fromJson(std::string(payload.substr(0, split))).object();
    const auto records = payload.substr(split + 1);
    if (meta["key"].toString() != key || records.empty() || records.size() % sizeof(MoveRecord))
        return std::nullopt;
    ProfileToolpathOperation op;
    op.operationId = def.id;
    op.rootFaceId = def.target.rootFaceId;
    op.rootWireId = def.target.rootWireId;
    op.sourceFaceIds = def.target.sourceFaceIds;
    op.algorithmId = def.algorithmId;
    op.sourceRegionIndex = 0; // same single-region input as regeneration
    op.finishPass = def.finishPass;
    op.restMachiningPreviousToolDiameter = def.restMachiningPreviousToolDiameter;
    op.outwardToolAxis = {meta["x"].toDouble(), meta["y"].toDouble(), meta["z"].toDouble()};
    auto& c = op.contour;
    c.ok = true;
    c.warning = meta["warning"].toString();
    c.restMachining = meta["rest"].toBool();
    c.restMachiningPreviousToolDiameter = def.restMachiningPreviousToolDiameter;
    c.noRestMaterial = meta["noRest"].toBool();
    c.depthLayerCount = meta["layers"].toInt();
    c.radialPassCount = meta["rings"].toInt();
    c.toolRadius = meta["radius"].toDouble();
    c.radialStepOver = meta["stepOver"].toDouble();
    c.finalOffset = meta["offset"].toDouble();
    c.safeHeightOffset = meta["safe"].toDouble();
    c.clearanceHeightOffset = meta["clearance"].toDouble();
    c.moves.reserve(records.size() / sizeof(MoveRecord));
    for (size_t offset = 0; offset < records.size(); offset += sizeof(MoveRecord)) {
        MoveRecord data;
        std::memcpy(&data, records.data() + offset, sizeof(data));
        const auto& g = data.geometry;
        const auto& f = data.fields;
        if (!std::ranges::all_of(g, [](double v){ return std::isfinite(v); }) ||
            f[0] < 0 || f[0] > int(ToolpathMoveType::Retract) ||
            f[1] < 0 || f[1] > int(ToolpathMoveIntent::PocketHelicalRampEntry)) return std::nullopt;
        c.moves.push_back({ToolpathMoveType(f[0]), {g[0], g[1], g[2]}, {g[3], g[4], g[5]},
                           f[2], f[3], f[4], g[6], ToolpathMoveIntent(f[1])});
    }
    c.primitives.reserve(c.moves.size());
    appendLinearPrimitives(c.primitives, c.moves, 0, c.moves.size());
    hits_.insert(def.id);
    return op;
}

void ProfileSimulationCache::store(const MachiningJob& job) const
{
    const auto* batch = job.profileResult();
    if (!enabled() || !batch || batch->cancelled || !batch->failures.empty() ||
        !batch->safetyValidation.ok()) return;
    std::error_code ec;
    std::filesystem::create_directories(directory_, ec);
    if (ec) return;
    for (const auto& op : batch->operations) {
        if (hits_.contains(op.operationId)) continue;
        const auto& defs = job.definition().profileOperations;
        const auto def = std::ranges::find(defs, op.operationId, &ProfileOperationDefinition::id);
        if (def == defs.end() || def->state == JobOperationState::Error) continue;
        const auto key = cacheKey(buildHash_, job, *def);
        std::string bytes;
        if (!key.empty() && encode(op, key, bytes))
            writeFileAtomically(pathUtf8(directory_ / key), bytes);
    }
}
}
