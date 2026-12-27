# Graph Report - ESP32  (2026-12-23)

## Corpus Check
- cluster-only mode — file stats not available

## Summary
- 26 nodes · 44 edges · 4 communities (2 shown, 2 thin omitted)
- Extraction: 100% EXTRACTED · 0% INFERRED · 0% AMBIGUOUS
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- ESP32.ino
- stateLock
- taskControl
- taskUltrasonic

## God Nodes (most connected - your core abstractions)
1. `stateLock()` - 9 edges
2. `stateUnlock()` - 9 edges
3. `taskControl()` - 4 edges
4. `taskUltrasonic()` - 4 edges
5. `taskAnalog()` - 3 edges
6. `taskCamUart()` - 3 edges
7. `taskEncoder()` - 3 edges
8. `taskIMU()` - 3 edges
9. `taskMonitor()` - 3 edges
10. `taskTemperature()` - 3 edges

## Surprising Connections (you probably didn't know these)
- `taskControl()` --calls--> `stateLock()`  [EXTRACTED]
  ESP32/ESP32.ino → ESP32/ESP32.ino  _Bridges community 1 → community 2_
- `taskUltrasonic()` --calls--> `stateLock()`  [EXTRACTED]
  ESP32/ESP32.ino → ESP32/ESP32.ino  _Bridges community 1 → community 3_

## Import Cycles
- None detected.

## Communities (4 total, 2 thin omitted)

### Community 1 - "stateLock"
Cohesion: 0.43
Nodes (8): stateLock(), stateUnlock(), taskAnalog(), taskCamUart(), taskEncoder(), taskIMU(), taskMonitor(), taskTemperature()

### Community 2 - "taskControl"
Cohesion: 0.67
Nodes (3): setMotorPwm(), setup(), taskControl()

## Knowledge Gaps
- **2 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `stateLock()` connect `stateLock` to `ESP32.ino`, `taskControl`, `taskUltrasonic`?**
  _High betweenness centrality (0.031) - this node is a cross-community bridge._
- **Why does `stateUnlock()` connect `stateLock` to `ESP32.ino`, `taskControl`, `taskUltrasonic`?**
  _High betweenness centrality (0.031) - this node is a cross-community bridge._
- **Why does `taskControl()` connect `taskControl` to `ESP32.ino`, `stateLock`?**
  _High betweenness centrality (0.004) - this node is a cross-community bridge._