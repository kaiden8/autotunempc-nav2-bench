// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
// Auto-generated compile-time plant & tuning constants (bit-for-bit parity with config/mpc_params.yaml).
// Zero ROS 2 dependency. Engine commit: 70b0d17f975666e3e06c91a895cb0434743889b6
#ifndef AUTOTUNEMPC_CORE_PLANT_CONFIG_HPP_
#define AUTOTUNEMPC_CORE_PLANT_CONFIG_HPP_

#include <array>
#include <cstddef>

#define AUTOTUNEMPC_HAS_TERRAIN_PARAM 1

namespace autotunempc {

inline constexpr bool kEvaluationDemoLock = false;
inline constexpr double kEvalDemoMaxVelMps = 0.46;
inline constexpr double kEvalDemoMaxOmegaRadps = 1.90;
inline constexpr double kEvalDemoMaxAccelLinMps2 = 0.90;
inline constexpr double kEvalDemoMaxAccelAngRadps2 = 3.20;

inline constexpr std::size_t kNx = 3;
inline constexpr std::size_t kNu = 2;
inline constexpr std::size_t kNd = 2;
inline constexpr std::size_t kNdSlot = 2;
inline constexpr std::size_t kHorizon = 30;
inline constexpr std::size_t kMaxDelaySteps = 8;

// Non-SIL engineering note: exported helpers are not a certified safety function.
inline constexpr double kDt = 0.05;
inline constexpr int kHeadingIndex = 2;
inline constexpr bool kUnboundedWorldXY = true;
inline constexpr std::size_t kNbx = 0;
inline constexpr std::array<std::size_t, 1> kIdxbx = {0};
inline constexpr bool kHoverSafe = false;
inline constexpr bool kSafeCorridors = true;
inline constexpr std::size_t kSafeDim = 2;
inline constexpr std::size_t kNSafe = 8;

inline constexpr std::size_t kNpAcados = 42;
inline constexpr bool kEnableOcpObstacles = true;
inline constexpr std::size_t kMaxOcpObstacles = 4;
inline constexpr std::size_t kNhStage = 14;
inline constexpr std::size_t kObsLhOffset = 10;
inline constexpr double kDefaultRobotRadiusM = 0.33335988060952987;
inline constexpr double kDefaultCbfExtraMarginM = 0.0;
inline constexpr bool kDefaultCbfSafetyFilter = false;
inline constexpr double kDefaultCbfLookaheadM = 0.08;
inline constexpr std::array<double, 2> kDefaultCbfWeights = {4.0, 1.0};
inline constexpr bool kDefaultScrubEnvelope = false;
inline constexpr double kDefaultMaxSpotTurnRadps = 0.8;
inline constexpr double kDefaultScrubSpeedGain = 0.4;
inline constexpr double kDefaultAciMaxPadM = 0.15;
inline constexpr bool kHasTerrainParam = true;
inline constexpr std::size_t kAcadosAlphaTerrainIdx = 29;
inline constexpr std::size_t kNyAcados = 7;
inline constexpr std::size_t kNyEAcados = 3;

inline constexpr int kDefaultActuatorDelaySteps = 0;
inline constexpr int kDefaultMaxFallbackSteps = 2;
inline constexpr bool kDefaultObserverEnabled = false;
inline constexpr bool kDefaultBodyVelocityEso = false;
inline constexpr double kDefaultObserverGain = 0.25;
inline constexpr double kDefaultObserverLpfCutoffHz = 1.0;
inline constexpr double kDefaultObserverLpfAlpha = 0.26959730895135436;
inline constexpr bool kDefaultHasDhatMax = false;
inline constexpr double kDefaultDhatMax = 0.0;
inline constexpr double kDefaultOdomTimeoutS = 0.15;
inline constexpr int kDefaultOdomRecoverySamples = 3;
inline constexpr int kDefaultFrozenStampLimit = 5;
inline constexpr double kDefaultGoalPosTol = 0.035;
inline constexpr double kDefaultGoalYawTol = 0.08;
inline constexpr double kDefaultGoalReengageFactor = 1.5;
inline constexpr bool kDefaultIgnoreGoalYaw = false;
inline constexpr double kDefaultObstacleQSoften = 1.0;
inline constexpr double kDefaultCurvatureRdBoost = 1.0;
inline constexpr bool kOcpCbfEnabled = false;
inline constexpr double kOcpCbfAlpha = 0.35;
inline constexpr bool kEnableResidualDynamics = false;
inline constexpr bool kResidualInDynamics = false;
inline constexpr double kDefaultKktEqTol = 5.0e-2;
inline constexpr double kDefaultKktColdEqTol = 1.5e-1;
inline constexpr double kDefaultKktIneqTol = 1.0e-2;
inline constexpr double kDefaultKktStatTol = 1.0e2;
inline constexpr double kDefaultKktCompTol = 1.0e2;

inline constexpr const char* kPlantId = "icr_skid_steer";
inline constexpr const char* kEngineCommit = "70b0d17f975666e3e06c91a895cb0434743889b6";
inline constexpr bool kIsUnicycleLike = true;
inline constexpr bool kIsIcrSkidSteer = true;
inline constexpr bool kIsIcrLagged = false;
inline constexpr bool kIsAccelInputDiffDrive = false;
inline constexpr bool kIsOmniMecanum = false;
inline constexpr bool kIsAckermann = false;
inline constexpr bool kIsAckermannLagged = false;
inline constexpr bool kSupportsBodyVelocityEso = true;
inline constexpr double kOmniDragX = 0.0;
inline constexpr double kOmniDragY = 0.0;
inline constexpr double kOmniDragYaw = 0.0;
inline constexpr double kWheelbase = 0.3;
inline constexpr double kUndersteerGradient = 0.0;
inline constexpr double kAckermannTauV = 0.0;
inline constexpr double kAckermannTauDelta = 0.0;
inline constexpr double kLateralSlip = 0.16;
inline constexpr double kTrackWidthFactor = 1.0;
inline constexpr double kYIcrBias = 0.0;
inline constexpr double kTurnDrag = 0.0;
inline constexpr double kIcrTauV = 0.0;
inline constexpr double kIcrTauOmega = 0.0;
inline constexpr double kRocDeltaChi = 0.0;
inline constexpr double kRocTransitionRadiusM = 1.5;
inline constexpr double kRocDeltaXIcr = 0.0;

inline constexpr std::array<double, kNx> kX0 = {0.0, 0.0, 0.0};
inline constexpr std::array<double, kNx> kXRef = {9.5, 0.0, 0.0};
inline constexpr std::array<double, kNu> kUPrev = {0.0, 0.0};
inline constexpr std::array<double, kNdSlot> kNominalDisturbance = {0.0, 0.0};
inline constexpr std::array<double, kNx> kXMin = {-1000000.0, -1000000.0, -1000000.0};
inline constexpr std::array<double, kNx> kXMax = {1000000.0, 1000000.0, 1000000.0};
inline constexpr std::array<double, kNu> kUMin = {-0.35, -1.9};
inline constexpr std::array<double, kNu> kUMax = {0.5, 1.9};
inline constexpr std::array<double, kNu> kDuMin = {-0.35, -0.55};
inline constexpr std::array<double, kNu> kDuMax = {0.35, 0.55};
inline constexpr std::array<double, kNu> kHoverCommand = {0.0, 0.0};
inline constexpr std::array<double, kNx> kObserverClip = {0.5, 0.5, 0.35};

// Row-major tuned weight matrices matching config/mpc_params.yaml & METHODS_AND_TUNING.md.
inline constexpr std::array<double, kNx * kNx> kQ = {14.0, 0.0, 0.0, 0.0, 14.0, 0.0, 0.0, 0.0, 3.5};
inline constexpr std::array<double, kNu * kNu> kR = {0.08, 0.0, 0.0, 0.15};
inline constexpr std::array<double, kNu * kNu> kRd = {0.1, 0.0, 0.0, 0.2};
inline constexpr std::array<double, kNx * kNx> kQf = {45.0, 0.0, 0.0, 0.0, 45.0, 0.0, 0.0, 0.0, 14.0};
inline constexpr std::array<double, kNx * kNu> kNCross = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

// Optional performance-variable residual mapping (z = G x + H u) for acados NONLINEAR_LS.
inline constexpr bool kPvActive = false;
inline constexpr std::size_t kPvNz = 0;
inline constexpr std::size_t kPvNzF = 0;
inline constexpr bool kPvHasRate = false;
inline constexpr std::size_t kPvNy = 3;
inline constexpr bool kPvAddBase = false;
inline constexpr bool kPvHasZRef = false;
inline constexpr bool kPvHasZRefF = false;
inline constexpr std::array<double, 1> kPvG = {0.0};
inline constexpr std::array<double, 1> kPvH = {0.0};
inline constexpr std::array<double, 1> kPvGf = {0.0};
inline constexpr std::array<double, 1> kPvZRef = {0.0};
inline constexpr std::array<double, 1> kPvZRefF = {0.0};
inline constexpr std::array<int, 1> kPvZRefMask = {0};
inline constexpr std::array<int, 1> kPvZRefFMask = {0};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_PLANT_CONFIG_HPP_
