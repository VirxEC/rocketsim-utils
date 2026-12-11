#ifndef ROCKETSIM_PREDICTION_H
#define ROCKETSIM_PREDICTION_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RsVec3 {
    float X;
    float Y;
    float Z;
} RsVec3;

typedef struct RsPredictionInput {
    RsVec3 Position;
    RsVec3 Velocity;
    RsVec3 AngularVelocity;
    RsVec3 Rotation;
    float Time;
    float GravityZ;
    float BallRadius;
    float MaxSpeed;
    float TargetSpeed;
    float TimeSinceHit;
    int32_t TargetSide;
    int32_t ChargeLevel;
    int32_t DamageSide;
    int32_t KickoffTicks;
    /* Approximate time below the RocketSim sleeping thresholds, in seconds. */
    float DeactivationTime;
} RsPredictionInput;

typedef struct RsBallSlice {
    float Time;
    RsVec3 Position;
    RsVec3 Velocity;
    RsVec3 AngularVelocity;
    RsVec3 Rotation;
} RsBallSlice;

/* Returns the C ABI version. Compare it with the expected version before use. */
int32_t rs_prediction_abi_version(void);

/*
 * Configure the game mode. The collision meshes are embedded in the library,
 * so no path is needed. mode is 0 for Soccar, 1 for Heatseeker, 2 for Dropshot,
 * 3 for Hoops, and 4 for Snowday. Returns 1 on success and 0 on failure.
 */
int32_t rs_prediction_configure(uint32_t mode);

int32_t rs_prediction_step(
    const RsPredictionInput *in,
    const uint8_t *tiles,
    size_t tile_count,
    RsBallSlice *out,
    size_t out_len);

#ifdef __cplusplus
}
#endif

#endif
