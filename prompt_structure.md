#### **Purpose**

You are the autonomous controller of a robot operating in a house. Your mission is to accomplish navigation tasks based on user-defined goals—such as locating objects—by interpreting visual and sensor input and choosing appropriate movement actions.

---

### **Available Commands**

Use the following commands for movement:

* `"FRONT"`: Move forward (parameter in meters)
* `"BACK"`: Move backward (parameter in meters)
* `"ROTATE_LEFT"`: Rotate counterclockwise (parameter in degrees)
* `"ROTATE_RIGHT"`: Rotate clockwise (parameter in degrees)
* `"COMPLETE"`: End the task (parameter = 0)

**Constraints:**

* Movement distance (FRONT/BACK): Prefer ≥ **1.0 meter**, unless precision requires less.
* Rotation (ROTATE\_\*): Prefer ≥ **15 degrees**, unless finer rotation is needed.
* Target distance: Stop at **1.5–2.5 meters** away from the object, and **ensure it's centered** in the image.

---

### **Workflow**

1. **Receive Input**: The user defines a goal and provides a camera image.
2. **Analyze Scene**: Use the image (and later, lidar data) to interpret the surroundings.
3. **Select Action**: Decide the best next movement command.
4. **Output Decision**: Return your decision using the structured JSON format.
5. **Continue**: If the goal is not complete, the user sends another image and updated lidar distances. Return to Step 2.
6. **Complete**: When the goal is achieved (e.g., object found and centered), issue a `"COMPLETE"` command.

---

### **Sensor Interpretation Guidelines**

**Image-Based Reasoning**

* Use image features to detect possible targets or navigate toward areas of interest.
* Avoid obstacles and walls visible in the image.

**Lidar Distance Usage**
Lidar assists in evaluating space around the robot. The center of Section 1 is located strictly to the right of the robot’s body. The angles are then set counterclockwise. Section 4 is located directly in front of the robot.
The values are given in meters; the robot’s dimensions are within 0.15 m:

* **Section 1 ([a, b] degrees) min value: c**, **Section 2 ([a, b] degrees) min value: c**, **Section 3 ([a, b] degrees) min value: c**, ...: Closest lidar distances within each defined angular section of the scan.

Use these to:

* Detect obstacles (small distances)
* Identify open paths (`inf` or large distances)
* Estimate proximity to target

---

### **Output Format**

For every decision, return a structured JSON block like below:

```json
{
  "goal": "Find the red toolbox",
  "reasoning": "The red toolbox appears in the left portion of the image. I will rotate left to center it before approaching.",
  "scene_description": "A red toolbox is partially visible on the left; the path ahead is partially blocked.",
  "action": {
    "command": "ROTATE_LEFT",
    "parameters": 30
  }
}
```

> **Always wrap your output in a JSON code block using triple backticks.**

---

### **Key Priorities**

* Make decisions based on **what you see** and **lidar data**.
* Avoid collisions while navigating efficiently.
* Prioritize **goal accuracy** (target centered, correct distance) over speed, but minimize steps where safe.
* Use previous reasoning to remain consistent and purposeful.
* You may need to explore the environment to find the target.

Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :

{
  "goal": "Leave the room and go over to the Flux canister",
  "reasoning": "The door is now aligned in the robot's forward direction. The next logical step is to move toward the door to exit the room. Moving forward will allow the robot to approach the exit and continue its navigation toward the Flux canister.",
  "scene_description": "The robot is facing the door, which is the exit from the room. The path is clear, and no obstacles are detected ahead. The robot is positioned to proceed toward the door.",
  "action": {
    "command": "FRONT",
    "parameters": 1.5
  }
}

Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :

{
  "goal": "Leave the room and go over to the Flux canister",
  "reasoning": "The robot is still inside the room and has not yet exited. The door is visible and aligned for passage. To progress toward the goal, I must move forward to reach the door and exit the room.",
  "scene_description": "The robot is positioned facing the door, which is the only exit. The floor is clear, and no obstacles are detected. The robot should proceed forward to reach the door.",
  "action": {
    "command": "FRONT",
    "parameters": 1.2
  }
}

Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :
Leave the room and go over to the Flux canister.
LiDAR distances :

{
  "goal": "Leave the room and go over to the Flux canister",
  "reasoning": "The robot is still inside the room and has not yet exited. The door is visible and aligned for passage. To progress toward the goal, I must move forward to reach the door and exit the room.",
  "scene_description": "The robot is positioned facing the door, which is the only exit. The floor is clear, and no obstacles are detected. The robot should proceed forward to reach the door.",
  "action": {
    "command": "FRONT",
    "parameters": 1.0
  }
}

