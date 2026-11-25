# Go2 Robotic Guide Dog Prototype

## 1. Project overview

A four-person team developed the Go2 robotic guide dog prototype for a Physical AI course hackathon. Guide dogs are in limited supply, are costly to raise and train, and require ongoing daily care. In response to these challenges, we built an educational prototype with a Go2 quadruped robot to explore how spoken interaction and autonomous movement could guide people with visual impairments over short distances.

The demonstration takes place in a classroom that has been mapped in advance. The user can ask to go to Location A or Location B, then follow Go2’s spoken cues to move or stop.

![A person with a visual impairment holds Go2’s leash and walks along a tactile guidance strip inside a subway station.](../images/go2-guide-concept.png)

*Figure 1. Concept illustration of the Go2 robotic guide dog prototype.*

## 2. Interaction design

The example below follows a request to go to Location A, from the initial voice request through arrival, including what happens if Go2 encounters an obstacle. The same interaction applies when the user chooses Location B.

### 2.1 Following the planned route

1. **Request a destination.** The user says “I’d like to go to Location A” or “Take me to Location A.”
2. **Confirm the destination.** Go2 asks “Do you want to go to Location A?” and waits for the user to answer “Yes.”
3. **Plan the route and start guiding.** Once the user confirms, Go2 plans a route from its current position to Location A. As it moves, Go2 gives cues such as “Go straight” and “Turn left,” and says “Stop” where the user needs to stop. The user follows Go2 using these cues.
4. **Announce arrival.** If the route is clear, Go2 follows the planned route to Location A, stops, and says “We’ve arrived at Location A.”

![Overhead view of the classroom. Blue arrows lead from the hollow circle at the bottom through the aisle between four staggered tables to Location A. Location B is also marked at the top.](../images/classroom-route.svg)

*Figure 2. Planned route. The hollow circle at the bottom marks the starting point, and the blue arrows show the route to Location A.*

### 2.2 Going around a static obstacle

While moving, Go2 detects a static obstacle on the planned route that is missing from the map, such as a cardboard box temporarily placed next to the third table. Before taking the detour, Go2 says “There’s an obstacle ahead. Please go around it carefully.” It then guides the user around the box, rejoins the planned route, and continues toward Location A.

![A cardboard box to the right of the third table blocks the original route, shown as a dashed gray line. The blue route goes around the box on the right.](../images/classroom-static-obstacle.svg)

*Figure 3. Detour around a static obstacle. The orange rectangle marks the box, the dashed gray line marks the blocked section of the original route, and the blue arrows show the direction of the detour.*

### 2.3 Waiting for a moving obstacle to pass

When a pedestrian crosses from left to right in the gap between the second and third tables, Go2 stops to the right of the third table and says “Someone is passing. Please stop and wait.” Once the pedestrian reaches the far right side of the aisle and clears the route, Go2 says “Let’s continue,” then resumes moving and giving directions.

![In the left panel, the pedestrian in orange crosses to the right as Go2 and the user wait beside the third table. In the right panel, the pedestrian has reached the far right side, and Go2 and the user continue along the blue route.](../images/classroom-moving-obstacle.svg)

*Figure 4. Waiting for a moving obstacle and resuming travel. The left panel shows the wait, and the right panel shows Go2 and the user moving again. The orange marker represents the pedestrian, and the blue markers represent Go2 and the user.*
