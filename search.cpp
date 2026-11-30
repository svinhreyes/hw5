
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

    const int layerSize = 5000;
    const int focusDistance = 8000;
    const int strongSignal = 3;
    const int maxExtraDistance = 20000;

    std::vector<int> limits(robotCount, TETHER_LENGTH);
    std::vector<int> positions(robotCount, 0);

    // Store debris locations for each robot.
    std::vector<std::vector<int>> debris(robotCount);

    // Determine the maximum safe position of each robot.
    for (const Location &abyss : mothership.getAbysses())
    {
        if (abyss.robot >= 0 && abyss.robot < robotCount)
        {
            limits[abyss.robot] = std::min(
                limits[abyss.robot],
                abyss.segment - 1);
        }
    }

    // Get the initial positions of all robots.
    for (int robot = 0; robot < robotCount; ++robot)
    {
        positions[robot] =
            mothership.getRobotPosition(robot);
    }

    int activeRobot = mothership.getActiveRobot();

    // Count nearby debris using binary search.
    auto signalStrength = [&](int robot, int segment)
    {
        int strength = 0;

        int lower = segment - SIGNAL_RANGE;
        int upper = segment + SIGNAL_RANGE;

        int neighbors[3] = {
            robot,
            (robot + robotCount - 1) % robotCount,
            (robot + 1) % robotCount
        };

        for (int i = 0; i < 3; ++i)
        {
            int neighbor = neighbors[i];

            bool duplicate = false;

            for (int j = 0; j < i; ++j)
            {
                if (neighbors[j] == neighbor)
                {
                    duplicate = true;
                    break;
                }
            }

            if (duplicate)
            {
                continue;
            }

            const std::vector<int> &found =
                debris[neighbor];

            auto first = std::lower_bound(
                found.begin(), found.end(), lower);

            auto last = std::upper_bound(
                found.begin(), found.end(), upper);

            strength += static_cast<int>(last - first);
        }

        return strength;
    };

    SearchResult foundResult{false, Location{}};

    // Explore a robot's path and respond to strong signals.
    auto explore = [&](int robot, int target) -> bool
    {
        target = std::min(target, limits[robot]);

        if (positions[robot] >= target)
        {
            return false;
        }

        // Limit how far this exploration can be extended.
        const int maximumTarget = std::min(
            limits[robot],
            target + maxExtraDistance);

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

            // Return immediately when the wreck is found.
            if (result.reason == DriveStopReason::ShipwreckFound)
            {
                foundResult = {
                    true,
                    Location{robot, positions[robot]}
                };

                return true;
            }

            // Record debris and investigate strong signals.
            if (result.reason == DriveStopReason::DebrisFound)
            {
                debris[robot].push_back(positions[robot]);

                int strength = signalStrength(
                    robot, positions[robot]);

                if (strength >= strongSignal)
                {
                    int extendedTarget = std::min(
                        maximumTarget,
                        positions[robot] + focusDistance);

                    target = std::max(
                        target, extendedTarget);
                }
            }

            // Prevent an infinite loop if movement stops.
            if (result.segmentsMoved <= 0)
            {
                break;
            }
        }

        return false;
    };

    struct Candidate
    {
        int robot;
        int score;
    };

    // Explore the seafloor in layers.
    for (int layerStart = 0;
         layerStart < TETHER_LENGTH;
         layerStart += layerSize)
    {
        int layerEnd = std::min(
            TETHER_LENGTH,
            layerStart + layerSize);

        std::vector<Candidate> order;
        order.reserve(robotCount);

        // Calculate each robot's score once.
        for (int robot = 0; robot < robotCount; ++robot)
        {
            if (positions[robot] < limits[robot] &&
                positions[robot] < layerEnd)
            {
                int score = signalStrength(
                    robot, positions[robot]);

                order.push_back({robot, score});
            }
        }

        // Stop if all reachable paths have been explored.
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

        // Prioritize robots with stronger signals.
        std::sort(order.begin(), order.end(),
            [](const Candidate &a, const Candidate &b)
            {
                if (a.score != b.score)
                {
                    return a.score > b.score;
                }

                return a.robot < b.robot;
            });

        // Perform general exploration.
        for (const Candidate &candidate : order)
        {
            if (explore(candidate.robot, layerEnd))
            {
                return foundResult;
            }
        }

        // Identify promising paths after completing the layer.
        std::vector<Candidate> candidates;

        for (int robot = 0; robot < robotCount; ++robot)
        {
            if (positions[robot] >= limits[robot])
            {
                continue;
            }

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

        // Investigate up to three promising paths.
        const int maxCandidates = 3;

        int count = std::min(
            maxCandidates,
            static_cast<int>(candidates.size()));

        for (int i = 0; i < count; ++i)
        {
            int robot = candidates[i].robot;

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
