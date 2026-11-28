#include "../Systems.h"
#include "../Components.h"
#include "../../core/Constants.h"
#include "../../utils/MetricsLogger.h"

#include <algorithm>
#include <iostream>
#include <string>
#include <vector>

namespace {
    struct EngagementEvaluationResult {
        EngagementStatus status = EngagementStatus::ReadyToEngage;
        const MissileStats* missileStats = nullptr;
        std::string weaponKey;
        float distanceToTarget = 0.0f;
    };

    void PruneDeadEngagements(entt::registry& registry)
    {
        for (auto [entity, log] : registry.view<EngagementLog>().each())
        {
            std::erase_if(log.current, [&](const ActiveEngagement& eng)
            {
                return !registry.valid(eng.missileEntity) ||
                       registry.all_of<DeadTag>(eng.missileEntity);
            });
        }
    }

    std::string SelectWeapon(const Magazine& mag, const RadarTrack& threat) {
        bool needInterceptor = (threat.classification == ThreatClass::MISSILE_INBOUND ||
                                threat.classification == ThreatClass::AIRCRAFT);

        for (const auto& [weaponId, count] : mag.currentAmmo) {
            if (count <= 0) continue;

            const MissileStats& m = TacticalDatabase::GetMissile(weaponId);

            if (needInterceptor && m.isInterceptor) return weaponId;
            if (!needInterceptor && !m.isInterceptor) return weaponId;
        }

        // Fallback: Use anything available if no ideal weapon
        for (const auto& [weaponId, count] : mag.currentAmmo) {
            if (count > 0) return weaponId;
        }

        return ""; // No ammo at all
    }

    int CountActiveShotsAgainst(const EngagementLog& log, uint32_t systemTrackId) {
        int count = 0;
        for (const auto& eng : log.current) {
            if (!eng.missileAlive) continue;
            if (eng.globalTrackId == systemTrackId) count++;
        }
        return count;
    }

    entt::entity LaunchMissile(
        entt::registry& registry,
        entt::entity shooter,
        const Transform2D& shooterTransform,
        const Kinematics& shooterKin,
        const IFF& shooterIFF,
        const RadarTrack& target,
        const MissileStats& mStats,
        const std::string& weaponId)
    {
        auto missile = registry.create();

        const float distToTarget = MathUtils::GetDistance(shooterTransform.pos, target.pos);

        MathUtils::Vec2 initialHeading = {1.0f, 0.0f}; // Fallback: due east if the target is on top of us
        if (distToTarget > 0.001f) {
            initialHeading = MathUtils::GetDirection(shooterTransform.pos, target.pos);
        }

        registry.emplace<SeekerHead>(missile,
            shooter,
            target.globalTrackId,
            mStats.seekerType,
            mStats.seekerRangeNM,
            GuidancePhase::MIDCOURSE_DATALINK,
            target.pos,
            target.vel,
            target.altitude,
            mStats.isInterceptor,
            0.0f, // Time since last correlation
            0.0f, // Time since launch (seconds)
            mStats.maxLateralGs,
            true,
            target.verticalVelocityNMPerSec,
            target.lastMeasurementTimeSec
            );

        registry.emplace<Transform2D>(missile,
            shooterTransform.pos, shooterTransform.altitude, shooterTransform.heading);

        float launchSpeedKnots = mStats.maxSpeedKnots * LAUNCH_SPEED_FRACTION;
        registry.emplace<Kinematics>(missile,
            shooterKin.velocity,  // velocity
            initialHeading,    // headingVector
            mStats.maxSpeedKnots, // maxSpeedKnots
            launchSpeedKnots,  // currentSpeedKnots
            mStats.maxSpeedKnots, // desiredSpeedKnots
            50.0f);               // accelerationRate

        auto& aero = registry.emplace<Aerodynamics>(missile,
            mStats.massKg, 1.0f / mStats.massKg, mStats.areaM2,
            mStats.thrustNewtons, mStats.maxFuelKg, mStats.burnRateKgSec,
            mStats.cruiseAltitudeMeters);
        aero.maxManeuverGs = mStats.maxLateralGs;

        // First altitude order, so the missile has one before guidance gets its first look at it
        aero.desiredAltitudeMeters = Systems::PlanMissileAltitude(
            registry.get<Transform2D>(missile), registry.get<Kinematics>(missile),
            aero, registry.get<SeekerHead>(missile));

        float baseReliability = 0.9f; // Todo: Pull this from JSON file
        registry.emplace<Warhead>(missile,
            mStats.warheadYield, mStats.lethalRadiusNM,
            mStats.lethalRadiusNM * mStats.lethalRadiusNM,
            baseReliability, weaponId, shooter);

        registry.emplace<RadarSignature>(missile, mStats.rcsM2, mStats.rcsFourthRoot);
        registry.emplace<IFF>(missile, shooterIFF.isHostile);

        Systems::RecordMissileFired(registry, shooter, missile,
            static_cast<int>(target.classification), weaponId, distToTarget);

        return missile;
    }

    EngagementEvaluationResult EvaluateEngagement(
        entt::registry& registry,
        const Transform2D& transform,
        const Magazine& mag,
        const EngagementLog& log,
        const RadarTrack& threat,
        const IFF& iff)
    {
        EngagementEvaluationResult result;

        if (mag.fireCooldown > 0.0f) {
            result.status = EngagementStatus::WeaponOnCooldown;
            return result;
        }

        if (threat.consistentObservationSec < MIN_OBSERVATION_TIME_SEC) {
            result.status = EngagementStatus::TrackUnconfirmed;
            return result;
        }

        if (threat.lifecycle != TrackLifecycle::CONFIRMED) {
            result.status = EngagementStatus::TrackUnconfirmed;
            return result;
        }

        if (threat.ageSec > TRACK_ACTIONABLE_FRESHNESS_SEC) {
            result.status = EngagementStatus::TrackStale;
            return result;
        }

        // --- Shoot-Look-Shoot Logic ---
        int activeShots = CountActiveShotsAgainst(log, threat.globalTrackId);
        if (activeShots >= MAX_SHOTS_PER_THREAT ||
           (activeShots == 1 && threat.timeToImpactSec > MAX_TTI_FOR_SECOND_SHOT_SEC)) {
            result.status = EngagementStatus::MaxShotsInFlight;
            return result;
        }
        // --- Weapon & Range Selection ---
        std::string selectedWeapon = SelectWeapon(mag, threat);
        if (selectedWeapon.empty()) {
            result.status = EngagementStatus::NoCompatibleWeapon;
            return result;
        }

        // Assign the pointer once; we know it's valid past this point
        result.weaponKey = selectedWeapon;
        result.missileStats = &TacticalDatabase::GetMissile(selectedWeapon);
        result.distanceToTarget = MathUtils::GetDistance(transform.pos, threat.pos);

        if (result.distanceToTarget > result.missileStats->maxRangeNM) {
            result.status = EngagementStatus::OutOfRange;
            return result;
        }
        if (result.distanceToTarget < MIN_ENGAGEMENT_RANGE_NM) {
            result.status = EngagementStatus::BelowMinRange;
            return result;
        }

        int currentAmmo = mag.currentAmmo.at(selectedWeapon);
        int maxAmmo = mag.maxAmmo.at(selectedWeapon);
        int reserveThreshold = std::max(1, static_cast<int>(maxAmmo * MIN_AMMO_RESERVE_RATIO));

        if (currentAmmo <= reserveThreshold && threat.classification != ThreatClass::MISSILE_INBOUND) {
            result.status = EngagementStatus::AmmoReserveProtected;
            return result;
        }

        // --- Datalink check to see if we're already targeting this ---
        // Todo: Needs more nuance... a missile inbound in 20 minutes does not require multiple ships to fire at it
        auto& sharedPicture = registry.ctx().get<SharedThreatPicture>();
        if (threat.classification != ThreatClass::MISSILE_INBOUND && sharedPicture.IsAssigned(iff.isHostile, threat.globalTrackId)) {
            result.status = EngagementStatus::TargetAlreadyAssigned;
            return result;
        }

        result.status = EngagementStatus::ReadyToEngage;
        return result;
    }

    bool SortThreatsByPriority(
        const std::unordered_map<uint32_t, MasterTrackTable::GlobalTrack>& globalTracks,
        std::vector<const RadarTrack*>& outTracks)
    {
        outTracks.clear();
        if (globalTracks.empty()) return false;

        // Collect pointers to the actual RadarTrack objects
        for (const auto& [globalTrackId, globalTrack] : globalTracks)
        {
            const RadarTrack& track = globalTrack.track;

            if (track.lifecycle == TrackLifecycle::DESTROYED ||
                track.lifecycle == TrackLifecycle::MISSING ||
                track.lifecycle == TrackLifecycle::TENTATIVE) {
                continue;
            }

            outTracks.push_back(&track);
        }
        if (outTracks.empty()) return false;

        // Sort by threat score, highest priority first
        std::sort(outTracks.begin(), outTracks.end(),
            [](const RadarTrack* a, const RadarTrack* b)
            {
            return a->threatScore > b->threatScore;
            });

        return true;
    }
}

void Systems::CombatSystem(entt::registry& registry) {
    auto& masterTable = registry.ctx().get<MasterTrackTable>();
    auto& sharedPicture = registry.ctx().get<SharedThreatPicture>();
    PruneDeadEngagements(registry);

    auto combatView = registry.view<Transform2D, IFF, Magazine, AutonomousGuidance, EngagementLog>();

    combatView.each([&](entt::entity entity,
                        Transform2D& transform,
                        IFF& iff,
                        Magazine& mag,
                        AutonomousGuidance& brain,
                        EngagementLog& log)
    {
        // Tick down weapon firing cooldown
        if (mag.fireCooldown > 0.0f) {
            mag.fireCooldown -= fixedDelta;
            if (mag.fireCooldown < 0.0f) mag.fireCooldown = 0.0f;
        }

        if (brain.currentState != TacticalState::STANDOFF &&
            brain.currentState != TacticalState::DEFEND &&
            brain.currentState != TacticalState::INTERCEPT) return;

        std::vector<const RadarTrack*> tracks;

        // Does the lookup, sorts in place, and bails out if empty/missing
        auto& side = masterTable.GetSide(iff.isHostile);

        if (!SortThreatsByPriority(side.activeGlobalTracks, tracks)) return;

        // Loop through the sorted tracks at the pointer
        for (const RadarTrack* threat : tracks)
        {
            EngagementEvaluationResult eval =  EvaluateEngagement(registry, transform, mag, log, *threat, iff);

            if (eval.status != EngagementStatus::ReadyToEngage) continue;

            // Assign the target to this ship
            sharedPicture.Assign(iff.isHostile, threat->globalTrackId, entity);

            auto missileEntity = LaunchMissile(registry, entity, transform,
                registry.get<Kinematics>(entity), iff, *threat, *eval.missileStats, eval.weaponKey);

            if (VERBOSE_COMBAT_LOG) {
                std::cout << "[T=" << Systems::GetSimTime(registry) << "s] [FIRE] Entity "
                    << static_cast<uint32_t>(entity) << " launched " << eval.weaponKey
                    << " at threat (class=" << static_cast<int>(threat->classification)
                    << ", trackID=" << threat->globalTrackId
                    << ", dist=" << eval.distanceToTarget
                    << "nm, TTI=" << threat->timeToImpactSec << "s)\n";
            }

            log.current.push_back({
                .globalTrackId = threat->globalTrackId,
                .missileEntity = missileEntity,
                .timeFiredSec = GetSimTime(registry),
                .missileAlive = true
            });

            log.totalMissilesFired++;
            mag.currentAmmo[eval.weaponKey]--;

            mag.fireCooldown = WEAPON_COOLDOWN;

            break;
        }
    });
}