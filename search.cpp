
/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <vector>

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

SearchResult Search::findShipwreck()
{
    const int robotCount = mothership.getRobotCount();

    if (robotCount <= 0)
    {
        return {false, Location{}};
    }

    std::vector<int> limits(robotCount, TETHER_LENGTH);
    std::vector<int> positions(robotCount, 0);

    // Store debris locations for each robot.
    std::vector<std::vector<int>> debris(robotCount);

    for (const Location &abyss : mothership.getAbysses())
    {
        if (abyss.robot >= 0 && abyss.robot < robotCount)
        {
            limits[abyss.robot] = std::min(
                limits[abyss.robot], abyss.segment - 1);
        }
    }

    for (int robot = 0; robot < robotCount; ++robot)
    {
        positions[robot] = mothership.getRobotPosition(robot);
    }

    int activeRobot = mothership.getActiveRobot();

    // Count debris near a particular location.
    auto signalStrength = [&](int robot, int segment)
    {
        int strength = 0;

        for (int offset = -1; offset <= 1; ++offset)
        {
            int neighbor =
                (robot + offset + robotCount) % robotCount;

            const std::vector<int> &found = debris[neighbor];

            int lower = segment - SIGNAL_RANGE;
            int upper = segment + SIGNAL_RANGE;

            auto first = std::lower_bound(
                found.begin(), found.end(), lower);

            auto last = std::upper_bound(
                found.begin(), found.end(), upper);

            strength += static_cast<int>(last - first);
        }

        return strength;
    };

    // Drive one robot toward a target segment.
    // Return true immediately if the shipwreck is found.
    SearchResult foundResult{false, Location{}};

    auto explore = [&](int robot, int target) -> bool
    {
        target = std::min(target, limits[robot]);

        if (positions[robot] >= target)
        {
            return false;
        }

        if (activeRobot != robot)
        {
            mothership.switchToRobot(robot);
            activeRobot = robot;
        }

        while (positions[robot] < target)
        {
            int distance = std::min(
                MAX_SEGMENTS_PER_DRIVE,
                target - positions[robot]);

            DriveResult result =
                mothership.driveActiveRobot(distance);

            positions[robot] =
                mothership.getRobotPosition(robot);

            if (result.reason == DriveStopReason::ShipwreckFound)
            {
                foundResult = {
                    true,
                    Location{robot, positions[robot]}
                };

                return true;
            }

            if (result.reason == DriveStopReason::DebrisFound)
            {
                Location location{robot, positions[robot]};

                seafloorSurvey.recordDebris(location);

                // Robot positions only move forward, so debris
                // locations are stored in sorted order.
                debris[robot].push_back(positions[robot]);
            }

            // Prevent an infinite loop if movement stops.
            if (result.segmentsMoved <= 0)
            {
                break;
            }
        }

        return false;
    };

    const int layerSize = 5000;
    const int focusDistance = 8000;

    // General exploration progresses in layers.
    for (int layerStart = 0;
         layerStart < TETHER_LENGTH;
         layerStart += layerSize)
    {
        int layerEnd = std::min(
            TETHER_LENGTH, layerStart + layerSize);

        std::vector<int> order;
        order.reserve(robotCount);

        for (int robot = 0; robot < robotCount; ++robot)
        {
            if (positions[robot] < limits[robot] &&
                positions[robot] < layerEnd)
            {
                order.push_back(robot);
            }
        }

        if (order.empty())
        {
            bool unfinished = false;

            for (int robot = 0; robot < robotCount; ++robot)
            {
                if (positions[robot] < limits[robot])
                {
                    unfinished = true;
                    break;
                }
            }

            if (!unfinished)
            {
                break;
            }

            continue;
        }

        // Explore robots with stronger nearby signals first.
        std::sort(order.begin(), order.end(),
            [&](int a, int b)
            {
                int scoreA = signalStrength(a, positions[a]);
                int scoreB = signalStrength(b, positions[b]);

                if (scoreA != scoreB)
                {
                    return scoreA > scoreB;
                }

                return a < b;
            });

        for (int robot : order)
        {
            if (explore(robot, layerEnd))
            {
                return foundResult;
            }
        }

        // Identify promising paths after completing the layer.
        struct Candidate
        {
            int robot;
            int score;
        };

        std::vector<Candidate> candidates;

        for (int robot = 0; robot < robotCount; ++robot)
        {
            if (positions[robot] >= limits[robot])
            {
                continue;
            }

            // Only follow debris that is near the current
            // exploration frontier.
            int score = signalStrength(robot, layerEnd);

            if (score > 0)
            {
                candidates.push_back({robot, score});
            }
        }

        std::sort(candidates.begin(), candidates.end(),
            [](const Candidate &a, const Candidate &b)
            {
                if (a.score != b.score)
                {
                    return a.score > b.score;
                }

                return a.robot < b.robot;
            });

        // Follow up to three promising paths farther ahead.
        const int maxCandidates = 3;

        int count = std::min(
            maxCandidates,
            static_cast<int>(candidates.size()));

        for (int i = 0; i < count; ++i)
        {
            int robot = candidates[i].robot;

            // Avoid advancing too far on a weak signal.
            int distanceAhead = focusDistance;

            if (candidates[i].score == 1)
            {
                distanceAhead = 2000;
            }
            else if (candidates[i].score == 2)
            {
                distanceAhead = 4000;
            }

            int target = std::min(
                TETHER_LENGTH,
                layerEnd + distanceAhead);

            if (explore(robot, target))
            {
                return foundResult;
            }
        }
    }

    return {false, Location{}};
}
