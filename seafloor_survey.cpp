/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"
#include <algorithm> 

SeafloorSurvey::SeafloorSurvey(int robotCount) : debrisByRobot(robotCount)
{
}

//Record a debris discovery 
void SeafloorSurvey::recordDebris(Location location)
{
  debrisByRobot[location.robot].insert(location.segment);
}

//Count debris within a segment range  
static int countInRange(const std::set<int> &debris, int low, int high) {
  int count = 0;
  auto it = debris.lower_bound(low);

  while(it != debris.end() && *it <= high) {
    ++count;
    ++it;
  }
  return count;
}

//Calculate signal strength 
int SeafloorSurvey::getSignalStrength(Location location) const
{
  const int robotCount = debrisByRobot.size();

  if(robotCount == 0) {
    return 0;
  }
  const int low = std::max(0, location.segment - SIGNAL_RANGE);
  const int high = std::min(TETHER_LENGTH, location.segment + SIGNAL_RANGE);

  int signal = 0;

  //Count debris on this robot's path
  signal += countInRange(debrisByRobot[location.robot], low, high);

  //Find the neighboring robots (robots form a circle)
  int left = (location.robot - 1 + robotCount) % robotCount; 
  int right = (location.robot + 1) % robotCount; 

  //Count debris on the left robot
  if(left != location.robot) {
    signal += countInRange(debrisByRobot[left], low, high);
  }

  //Count debris on the right robot
  if(right != location.robot && right != left){
    signal += countInRange(debrisByRobot[right], low, high);
  }
  return signal;
}

/* EXAMPLE
bool SeafloorSurvey::hasDebris() const
{
  return !debrisLocations.empty();
}
*/