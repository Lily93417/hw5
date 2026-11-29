/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <vector>
#include <queue>

struct SearchCandidate {
  int robot;
  int segment;
  int signal;
  int sequence;
  int version;

  bool operator<(const SearchCandidate& other) const {
    if(signal != other.signal) {
      return signal < other.signal;
    }
    return sequence > other.sequence;
    
  }
};
Search::Search(Mothership &mothership)
    : mothership(mothership), seafloorSurvey(mothership.getRobotCount())
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

SearchResult Search::findShipwreck()
{
  const int robotCount = mothership.getRobotCount();

  std::priority_queue<SearchCandidate> candidates; 

  // Find the last safe segment for each robot.
  std::vector<int> lastSegment(robotCount);
  std::vector<int> versions(robotCount, 0);

  //Step 1: Organize the abyss information 
  std::vector<int> firstAbyss(robotCount, TETHER_LENGTH + 1); 

  for(const Location &abyss : mothership.getAbysses()) {
    firstAbyss[abyss.robot] = std::min(firstAbyss[abyss.robot], abyss.segment);
  }
  for (int robot = 0; robot < robotCount; ++robot) {
    lastSegment[robot] = std::min(TETHER_LENGTH, firstAbyss[robot] - 1);
  }
  int sequence = 0;

  // Add a robot to the priority queue if it has more path to explore.
  auto scheduleRobot = [&](int robot) {
    int position = mothership.getRobotPosition(robot);

    ++versions[robot];

    if (position < lastSegment[robot]) {
      int signal = seafloorSurvey.getSignalStrength({robot, position});

      candidates.push(SearchCandidate{robot, position, signal, sequence++, versions[robot]});
    }
  };

  // Initially schedule every robot.
  for (int robot = 0; robot < robotCount; ++robot) {
    scheduleRobot(robot);
  }

  // Keep searching while there are robots with safe paths remaining.
  while (!candidates.empty()) {

    SearchCandidate candidate = candidates.top();
    candidates.pop();

    int robot = candidate.robot;

    // Ignore outdated candidates.
    if (candidate.version != versions[robot]) {
      continue;
    }

    int position = mothership.getRobotPosition(robot);

    if (position >= lastSegment[robot]) {
      continue;
    }

    // Switch robots only when necessary.
    if (mothership.getActiveRobot() != robot) {
      mothership.switchToRobot(robot);
    }

  // Drive up to 10 consecutive chunks before choosing another robot.
  bool foundDebris = false;

  for (int i = 0; i < 10; ++i) {

    position = mothership.getRobotPosition(robot);

    if (position >= lastSegment[robot]) {
      break;
    }

    int safeDistance = lastSegment[robot] - position;

    DriveResult result = mothership.driveActiveRobot(
      std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance)
    );

    // We found the shipwreck!
    if (result.reason == DriveStopReason::ShipwreckFound) {
      return SearchResult{
        true,
        Location{robot, mothership.getRobotPosition(robot)}};
      }

      // Stop this batch when debris is found.
      if (result.reason == DriveStopReason::DebrisFound) {

        Location debris{
          robot,
          mothership.getRobotPosition(robot)
        };

        seafloorSurvey.recordDebris(debris);

        foundDebris = true;
        break;
      }
    }

    // Update priorities after the batch.
    if (foundDebris) {

      int left = (robot - 1 + robotCount) % robotCount;
      int right = (robot + 1) % robotCount;

      scheduleRobot(robot);
      scheduleRobot(left);

      if (right != left) {
        scheduleRobot(right);
      }
    }
    else {
      scheduleRobot(robot);
    }

    //   int left = (robot - 1 + robotCount) % robotCount;
    //   int right = (robot + 1) % robotCount;

    //   // Update the priorities of this robot and its neighbors.
    //   scheduleRobot(robot);
    //   scheduleRobot(left);

    //   if (right != left) {
    //     scheduleRobot(right);
    //   }
    // }
    // else {
    //   // No debris: continue exploring this robot's path.
    //   scheduleRobot(robot);
    // }
  }

  // Every reachable path has been explored.
  return SearchResult{false, Location{}};
  
}
