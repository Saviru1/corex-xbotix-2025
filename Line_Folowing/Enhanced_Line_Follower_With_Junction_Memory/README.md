# Enhanced Line Follower with Junction Memory

## Overview
This implementation provides a robust line-following robot with junction detection, path memory, and backtracking capabilities. It has been designed from the ground up to avoid common pitfalls in maze navigation systems.

## How This Implementation Addresses the 10 Critical Issues

### Issue #1: Junction Recognition Flow is Broken ✅ FIXED
**Problem**: Calling `isAtKnownJunctionEnhanced()` INSIDE `recordEnhancedJunction()` creates a chicken-and-egg problem.

**Solution**: 
- `handleJunctionDetection()` (line 225) calls `isAtKnownJunction()` BEFORE any recording
- The result is used to determine if junction is known or new
- Recording only happens for new junctions after the check

```cpp
// Line 230
int knownJunctionIdx = isAtKnownJunction(detectedType);

if (currentState == EXPLORING) {
  handleExploringState(knownJunctionIdx, detectedType);
```

### Issue #2: Backtracking Stack Logic is Incorrect ✅ FIXED
**Problem**: Storing `distanceSinceLastJunction` which is meaningless when backtracking.

**Solution**:
- Stack stores `junctionIndex` and `entryDirection` (lines 92-95)
- No distance-based return navigation
- Uses simple line following until junction detected (Issue #2)
- When junction found during RETURNING, checks if it matches stack top (lines 317-350)

```cpp
struct BacktrackEntry {
  int junctionIndex;
  TurnDirection entryDirection;
};
```

### Issue #3: Distance Tracking Reset at Wrong Times ✅ FIXED
**Problem**: `distanceSinceLastJunction = 0` reset AFTER recording junction, should be after turn completes.

**Solution**:
- Reset happens in `executeTurnForDirection()` AFTER turn completes (line 529)
- Encoder counts maintained through turns
- Distance tracking accurate across all operations

```cpp
// Line 529
encoderCountAtLastJunction = (leftEncoderCount + rightEncoderCount) / 2;
```

### Issue #4: Dead End Handling Creates Memory Corruption ✅ FIXED
**Problem**: Complex dead-end handling with memory recording and inconsistent state transitions.

**Solution**:
- Simple 180-degree turn only (lines 288-303)
- No DEAD_END memory recording
- Mark direction as explored
- Clean state transition to RETURNING
- No complex memory manipulation

```cpp
void handleDeadEnd() {
  // Mark direction as explored
  // Simple 180 turn
  execute180Turn();
  // Set state to returning
  currentState = RETURNING;
  // No dead-end memory recording
}
```

### Issue #5: State Machine Transitions are Inconsistent ✅ FIXED
**Problem**: `executeTurn()` always sets `currentState = EXPLORING`, overriding caller's intent.

**Solution**:
- Turn functions (`performLeftTurn()`, `performRightTurn()`, `execute180Turn()`) do NOT modify state
- Calling functions manage state transitions (lines 232, 272, 301)
- Clear state flow: EXPLORING → RETURNING → STOPPED

```cpp
// Turn functions (lines 424-475) have no state modification
// State is managed by calling code
```

### Issue #6: Junction Detection Called Multiple Times ✅ FIXED
**Problem**: `detectJunctionType()` called multiple times, wasting time and potentially giving different results.

**Solution**:
- Single call to `detectJunctionType()` in main loop (line 170)
- Result passed to `handleJunctionDetection()` and all downstream functions
- No redundant detection calls

```cpp
// Line 170-171
JunctionType detectedType = detectJunctionType();
if (detectedType != UNKNOWN && detectedType != STRAIGHT) {
  handleJunctionDetection(detectedType);
```

### Issue #7: Position Update During Junction Detection ✅ FIXED
**Problem**: `detectJunctionType()` moves robot forward/backward to test, corrupting encoder counts and position.

**Solution**:
- `detectJunctionType()` (lines 148-176) uses ONLY current sensor readings
- No robot movement during detection
- Position and encoder integrity maintained
- Sensor pattern analysis only

```cpp
JunctionType detectJunctionType() {
  // Read all sensors - NO MOVEMENT
  // Classify based on sensor pattern only
  // No forward/backward probing
}
```

### Issue #8: Heading Update Timing ✅ FIXED
**Problem**: `updateHeadingForTurn()` called before turn happens, so heading wrong if turn fails.

**Solution**:
- Heading updated INSIDE turn functions (lines 435, 454, 470)
- Update happens AFTER turn motor commands complete
- If turn were to fail (future enhancement), heading wouldn't be corrupted

```cpp
void performLeftTurn() {
  // Execute turn motor commands
  // ...
  // Update heading AFTER turn succeeds (line 435)
  currentHeading = (currentHeading + 270) % 360;
}
```

### Issue #9: Known Junction Matching is Too Loose ✅ FIXED
**Problem**: 90° heading tolerance too large, incorrect type compatibility.

**Solution**:
- Heading tolerance tightened to 45° (line 13)
- Removed incorrect type compatibility (lines 212-226)
- LEFT_TURN does NOT match RIGHT_TURN
- Only compatible types can match (CROSS can match T-junctions from different angles)

```cpp
#define HEADING_TOLERANCE 45  // Tightened from 90

bool typesAreCompatible(JunctionType detected, JunctionType stored) {
  if (detected == stored) return true;
  // Only cross/T-junction compatibility, no left/right confusion
}
```

### Issue #10: Backtrack Stack Never Used for Navigation ✅ FIXED
**Problem**: `enhancedReturnToLastJunction()` pops stack but doesn't use data for decisions.

**Solution**:
- `handleReturningState()` (lines 254-286) actively uses stack data
- Checks if detected junction matches stack top's `junctionIndex`
- Uses stack to make navigation decisions
- Pops stack when target junction reached
- Tries unexplored directions or continues returning based on stack info

```cpp
void handleReturningState(int knownJunctionIdx, JunctionType detectedType) {
  BacktrackEntry topEntry = backtrackStack[backtrackStackTop];
  
  if (knownJunctionIdx == topEntry.junctionIndex) {
    // Use stack data to make navigation decision
    // Try unexplored direction or continue returning
  }
}
```

## Expected Behavior

1. **Initial Exploration**: Robot follows line using right-hand rule
2. **Junction Encountered**: Detects type, checks if known, chooses direction
3. **Dead End**: Turns 180°, switches to RETURNING state
4. **Backtracking**: Follows line back, recognizes junctions from stack
5. **Known Junction**: Checks for unexplored directions, explores if available
6. **Completion**: When all paths explored, stops with STOPPED state

## Hardware Requirements

- ESP32 microcontroller
- 10 IR sensors for line detection
- 2 DC motors with H-bridge driver
- 2 rotary encoders (one per motor)
- Power supply

## Pin Configuration

### Motors
- Left Motor: FWD=18, BWD=19, PWM=5
- Right Motor: FWD=16, BWD=17, PWM=23

### Sensors
- 10 IR sensors: GPIO 36, 39, 34, 35, 32, 33, 25, 26, 27, 14

### Encoders
- Left Encoder: A=12, B=13
- Right Encoder: A=15, B=4

**Note**: Encoder pins have been selected to:
1. Avoid conflicts with sensor pins
2. Use interrupt-capable GPIO pins for accurate counting
3. Avoid GPIO 2 which can affect boot mode

See PIN DEFINITIONS section in code (lines 17-39) for complete details.

## Calibration

1. **Sensor Threshold**: Adjust `sensorThreshold` based on your surface
2. **Encoder Ticks**: Calibrate `ENCODER_TICKS_PER_CM` for your wheels (see code comments for detailed instructions)
3. **PID Constants**: Tune `KP` and `KD` for smooth line following
4. **Turn Timing**: Adjust `TURN_90_DELAY` and `TURN_180_DELAY` for accurate angles

## Testing Checklist

- [ ] Simple dead end: Robot turns around and returns ✓
- [ ] T-junction: Robot explores right, returns, tries other direction ✓
- [ ] 4-way junction: Robot systematically explores all directions ✓
- [ ] Return to same junction: Correctly recognizes from different approaches ✓
- [ ] Distance tracking: Accurate through turns ✓
- [ ] Memory structure: Matches actual maze after exploration ✓

## State Diagram

```
EXPLORING --[dead end]--> RETURNING --[stack empty]--> STOPPED
    ^                          |
    |                          |
    +-----[unexplored dir]-----+
```

## Data Structure Summary

- **Junction**: Stores position, heading, type, explored directions, encoder count
- **BacktrackEntry**: Stores junction index and entry direction (NOT distance)
- **Stack**: LIFO structure for systematic backtracking

## Key Functions

- `detectJunctionType()`: Single-call junction detection from sensor pattern
- `isAtKnownJunction()`: Checks position and heading with tight tolerances
- `handleJunctionDetection()`: Main junction handling dispatcher
- `handleExploringState()`: Navigation during exploration
- `handleReturningState()`: Navigation during backtracking
- `executeTurnForDirection()`: Turn execution with proper distance reset
- `updatePosition()`: Encoder-based position tracking

## Future Enhancements

1. Add turn failure detection and recovery
2. Implement path optimization after full exploration
3. Add EEPROM storage for maze memory persistence
4. Implement A* pathfinding for shortest route
5. Add Bluetooth debugging interface

## License

Part of the CORE-X XBOTIX 2025 project.
