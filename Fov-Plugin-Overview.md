# FovCullingSystem — Gazebo (gz-sim) Plugin Documentation

## 1. Overview

`FovCullingSystem` is a Gazebo Sim (`gz-sim`) **System plugin** that dynamically spawns and despawns simulated "objects" (modeled from a fixed SDF template) based on external velocity/pose data received over Gazebo Transport. It is designed for field-of-view (FOV) culling scenarios, where only objects currently relevant (e.g., visible/tracked) should exist in the simulation at any time.

Key responsibilities:
- Subscribe to an external topic publishing object poses/velocities.
- Decide which objects should exist ("desired" set) using a hysteresis/grace-period mechanism to avoid flicker.
- Spawn missing objects (batched) and despawn stale objects (capped per tick).
- Keep existing objects' poses updated when new state arrives.
- Log performance and backlog diagnostics.

**Plugin aliases:** `fov_culling_plugin::FovCullingSystem`

**Interfaces implemented:**
- `ISystemConfigure`
- `ISystemPreUpdate`
- `ISystemPostUpdate` (currently a no-op besides the pause check)

---

## 2. High-Level Flow

```
                    ┌─────────────────────────────┐
                    │        Configure()           │
                    │  - Resolve world name        │
                    │  - Build create/create_multi  │
                    │    service topic names       │
                    │  - Load model template SDF   │
                    │  - Subscribe to velocity topic│
                    └───────────────┬──────────────┘
                                    │
                                    ▼
        (async, background thread) OnObjectVelocities()
                    - Converts incoming msg → map<id, state>
                    - Stores into incomingState (mutex-protected)
                    - Sets hasIncomingState = true
                                    │
                                    ▼
┌───────────────────────────── PreUpdate() (every sim tick) ─────────────────────────────┐
│ 1. Skip if paused.                                                                      │
│ 2. Snapshot incomingState under lock → gotSnapshot flag.                                │
│ 3. If gotSnapshot → ApplyHysteresis(snapshot)                                           │
│      - Refresh desiredObjects, reset/increment missStreak per id,                       │
│        drop ids that exceed kMissThreshold.                                             │
│ 4. If no desired state has ever been computed, return early.                            │
│ 5. Remove tracked models no longer in desiredObjects → despawnQueue.                    │
│ 6. Drain despawnQueue (capped at kMaxDespawnPerTick) → ecm.RequestRemoveEntity().        │
│ 7. Determine if an ECM-wide name→entity lookup is needed                                │
│    (only if some desired id isn't yet tracked in `models`).                             │
│ 8. For each desired id not yet in `models`:                                             │
│      - Try resolve via nameToEntity lookup (already-spawned-but-untracked case)         │
│      - Else mark pending & push to spawnQueue (if not already pending)                  │
│ 9. Drain spawnQueue (capped at kMaxSpawnPerTick) → build a single                        │
│    EntityFactory_V batch → send via create_multiple service (async).                    │
│ 10. If gotSnapshot → update pose of every tracked model via SetWorldPoseCmd.            │
│ 11. Warn if spawn/despawn backlog exceeds kBacklogWarnThreshold.                         │
│ 12. Log PreUpdate duration (µs / ms).                                                   │
└──────────────────────────────────────────────────────────────────────────────────────┘
                                    │
                                    ▼
                    ┌─────────────────────────────┐
                    │        PostUpdate()          │
                    │  - Skip if paused (no-op)    │
                    └─────────────────────────────┘
```

### Data flow summary
```
External publisher
      │  (gz topic: /fov_culling/object_velocities)
      ▼
OnObjectVelocities()  ──►  incomingState (mutex-guarded)
                                   │  (consumed once per tick)
                                   ▼
PreUpdate() ──► ApplyHysteresis() ──► desiredObjects (+ missStreak)
                                   │
                    ┌──────────────┴───────────────┐
                    ▼                               ▼
         despawn objects no longer          spawn/track objects newly
         in desiredObjects                  present in desiredObjects
                    │                               │
                    ▼                               ▼
        ecm.RequestRemoveEntity()      create_multiple service (batched)
                                                     │
                                                     ▼
                                          OnCreateResponse() (async ack/log)
```

---

## 3. Class: `FovCullingSystem`

Inherits: `gz::sim::System`, `ISystemConfigure`, `ISystemPreUpdate`, `ISystemPostUpdate`

### 3.1 Public Methods

| Method | Signature | Purpose |
|---|---|---|
| `Configure` | `void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &, EntityComponentManager &_ecm, EventManager &)` | One-time setup when the plugin is loaded on the world entity. Resolves the world name, builds the `create` / `create_multiple` service topic strings, loads and caches the template model SDF (`modelTemplate`) from `modelSdfPath`, and subscribes to `/fov_culling/object_velocities`. Aborts (with `gzerr`) if the entity isn't a world or the template SDF fails to load. |
| `PreUpdate` | `void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm)` | Runs once per simulation step before physics. Performs the full culling pipeline: consume incoming state, apply hysteresis, despawn stale entities, spawn/track new ones, update poses, and log diagnostics/timing. Skipped entirely if the sim is paused. |
| `PostUpdate` | `void PostUpdate(const UpdateInfo &_info, const EntityComponentManager &_ecm)` | Runs once per step after physics. Currently only checks the pause flag; no additional logic implemented. |

### 3.2 Private Methods

| Method | Signature | Purpose |
|---|---|---|
| `ModelName` | `std::string ModelName(uint32_t _id) const` | Deterministically derives a model's simulation name from its numeric id: `"fov_object_" + id`. Used both when spawning and when resolving existing entities by name. |
| `CollisionBitmask` | `uint32_t CollisionBitmask(uint32_t _id) const` | Computes a collision bitmask for the object as `1u << (id % 8u)`, giving up to 8 distinct collision groups cycled by id. |
| `SetCollisionBitmask` | `void SetCollisionBitmask(sdf::ElementPtr _element, uint32_t _bitmask)` | Recursively walks the cloned model SDF tree and sets the value of the first `<collide_bitmask>` element(s) found to `_bitmask`. |
| `ApplyHysteresis` | `void ApplyHysteresis(const std::unordered_map<uint32_t, gz_proto_msgs::msgs::ObjectVelocity> &_snapshot)` | Core state-reconciliation logic. Merges a fresh snapshot into `desiredObjects`/`missStreak`, and for ids that were previously tracked/pending but are *absent* from the new snapshot, increments a miss counter; only once `missStreak` reaches `kMissThreshold` is the object actually dropped from `desiredObjects` (grace period against flicker/dropped messages). Sets `haveDesiredState = true`. |
| `AppendSpawnEntry` | `void AppendSpawnEntry(gz::msgs::EntityFactory_V &_batch, uint32_t _id, const gz_proto_msgs::msgs::ObjectVelocity &_state)` | Clones `modelTemplate`, renames it via `ModelName(_id)`, sets its collision bitmask via `SetCollisionBitmask`, serializes it to an SDF string, and appends it as one entry (`EntityFactory`) into the batch request `_batch`, including the spawn pose and `allow_renaming = false`. |
| `OnCreateResponse` | `void OnCreateResponse(const gz::msgs::Boolean &_reply, bool _result)` | Async service-call callback for the batched spawn request. Logs an error via `gzerr` if the request failed or was rejected. |
| `OnObjectVelocities` | `void OnObjectVelocities(const gz_proto_msgs::msgs::ObjectVelocityArray &_msg)` | Transport subscription callback (runs on a separate thread). Converts the incoming message into an `id → ObjectVelocity` map, then atomically (via `stateMutex`) stores it into `incomingState` and sets `hasIncomingState = true` for the next `PreUpdate` to consume. |

---

## 4. Member Variables

### 4.1 Constants

| Name | Type | Value | Purpose |
|---|---|---|---|
| `kMissThreshold` | `static constexpr int` | `5` | Number of consecutive ticks an id can be missing from incoming snapshots before it's removed from `desiredObjects` (hysteresis/grace period). |
| `kMaxSpawnPerTick` | `static constexpr int` | `100` | Max number of new models spawned (batched into one request) per `PreUpdate` call, to bound per-tick cost. |
| `kMaxDespawnPerTick` | `static constexpr int` | `100` | Max number of entities removed per `PreUpdate` call, to avoid overwhelming the physics broadphase rebuild in one tick. |
| `kBacklogWarnThreshold` | `static constexpr size_t` | `50` | Queue size (spawn or despawn) above which a warning is logged, indicating the per-tick caps may be too low for the sustained churn rate. |

### 4.2 Configuration / Identity

| Name | Type | Purpose |
|---|---|---|
| `modelSdfPath` | `const std::string` | Filesystem path to the SDF file defining the template model to clone for each spawned object. Currently hardcoded to `/home/akshit/gz_plugins_ws/catvehicle/chasis.sdf`. |
| `createService` | `std::string` | Topic name for the single-entity creation service: `/world/<world>/create` (built in `Configure`, not currently used directly). |
| `createMultipleService` | `std::string` | Topic name for the batched creation service: `/world/<world>/create_multiple`, used by `AppendSpawnEntry`/`PreUpdate` to spawn multiple models in one request. |
| `modelTemplate` | `sdf::ElementPtr` | Cached, parsed SDF element for the template model, cloned per spawn and customized (name + collision bitmask). |

### 4.3 State & Synchronization

| Name | Type | Purpose |
|---|---|---|
| `stateMutex` | `std::mutex` | Guards `incomingState` / `hasIncomingState`, which are written from the transport subscriber thread (`OnObjectVelocities`) and read from the simulation thread (`PreUpdate`). |
| `incomingState` | `std::unordered_map<uint32_t, ObjectVelocity>` | Latest raw snapshot received from the subscription, awaiting consumption by `PreUpdate`. Cleared once consumed. |
| `hasIncomingState` | `bool` | Flag indicating `incomingState` holds a fresh, unconsumed snapshot. |
| `desiredObjects` | `std::unordered_map<uint32_t, ObjectVelocity>` | The current "should exist" set of objects with their latest known pose/velocity, after hysteresis has been applied. Drives spawn/despawn/pose-update decisions. |
| `haveDesiredState` | `bool` | True once `ApplyHysteresis` has run at least once; gates the rest of `PreUpdate` so it doesn't act before any real state exists. |
| `missStreak` | `std::unordered_map<uint32_t, int>` | Per-id counter of consecutive ticks the id was absent from a fresh snapshot; reset to 0 whenever the id reappears, and drives removal from `desiredObjects` once it reaches `kMissThreshold`. |

### 4.4 Entity Tracking & Queues

| Name | Type | Purpose |
|---|---|---|
| `models` | `std::unordered_map<uint32_t, Entity>` | Mapping from object id → the live Gazebo `Entity` currently representing it in the simulation. |
| `spawnPending` | `std::unordered_set<uint32_t>` | Set of ids that have been queued for spawning but not yet confirmed/tracked in `models`, used to avoid duplicate queue entries. |
| `spawnQueue` | `std::deque<uint32_t>` | FIFO queue of ids awaiting a spawn request, drained up to `kMaxSpawnPerTick` per tick. |
| `despawnQueue` | `std::deque<Entity>` | FIFO queue of entities awaiting removal, drained up to `kMaxDespawnPerTick` per tick. |

### 4.5 Transport

| Name | Type | Purpose |
|---|---|---|
| `node` | `gz::transport::Node` | Gazebo Transport node used both to subscribe to `/fov_culling/object_velocities` and to issue the async `create_multiple` service request. |

---

## 5. Notable Design Details

- **Batched spawning**: Instead of one service call per model, all pending spawns in a tick are combined into a single `EntityFactory_V` request sent once via `createMultipleService`, reducing service-call overhead when many objects appear at once.
- **Per-tick caps**: Both spawning (`kMaxSpawnPerTick`) and despawning (`kMaxDespawnPerTick`) are capped to avoid large one-tick spikes (e.g., physics broadphase rebuild cost), with any overflow persisting in the queues across ticks.
- **Hysteresis / grace period**: Objects aren't despawned the instant they're missing from one snapshot; they persist with their last known state for `kMissThreshold` consecutive misses, guarding against flicker or dropped messages.
- **Conditional ECM lookup**: The potentially expensive `ecm.Each<...>` full scan for name→entity resolution only runs when at least one desired id isn't already tracked, rather than every tick.
- **Conditional pose updates**: `SetWorldPoseCmd` is only re-issued when a fresh snapshot (`gotSnapshot`) was actually received that tick, avoiding redundant per-tick cost that would otherwise scale with model count.
- **Deterministic collision grouping**: Each object's collision bitmask is `1u << (id % 8)`, cycling through 8 possible groups based on id.
- **Diagnostics**: `PreUpdate` logs its own execution time (µs/ms) every tick, and separately warns if either queue's backlog exceeds `kBacklogWarnThreshold`, signaling the per-tick caps can't keep up with churn.

---

## 6. Known Limitations / Observations

- `modelSdfPath` is a hardcoded absolute path (`/home/akshit/...`), which is machine-specific and not portable — likely should be an SDF plugin parameter.
- `createService` (single-entity create) is built in `Configure` but never actually used elsewhere in the code; only `createMultipleService` is used.
- `PostUpdate` currently has no functional logic beyond the pause check.
- `PreUpdate` logs a timing message via `gzmsg` on **every** tick, which may be verbose for long-running simulations.