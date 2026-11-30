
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
    const int maxExtraDistance = 50000;

    std::vector<int> limits(robotCount, TETHER_LENGTH);
    std::vector<int> positions(robotCount, 0);

    // Store discovered debris for each robot.
    std::vector<std::vector<int>> debris(robotCount);

    // Track the strongest signal discovered during a layer.
    std::vector<int> bestScores(robotCount, 0);
    std::vector<int> bestSegments(robotCount, 0);

    // Determine each robot's maximum safe position.
    for (const Location &abyss : mothership.getAbysses())
    {
        if (abyss.robot >= 0 && abyss.robot < robotCount)
        {
            limits[abyss.robot] = std::min(
                limits[abyss.robot],
                abyss.segment - 1);
        }
    }

    // Record the starting position of each robot.
    for (int robot = 0; robot < robotCount; ++robot)
    {
        positions[robot] =
            mothership.getRobotPosition(robot);
    }

    int activeRobot = mothership.getActiveRobot();

    // Count debris on a robot's path and neighboring paths.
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

    // Drive a robot toward its target.
    auto explore = [&](int robot, int target) -> bool
    {
        target = std::min(target, limits[robot]);

        if (positions[robot] >= target)
        {
            return false;
        }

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

            // Stop immediately when the shipwreck is found.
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
                int segment = positions[robot];

                debris[robot].push_back(segment);

                int strength = signalStrength(
                    robot, segment);

                // Update the strongest recorded signal.
                int neighbors[3] = {
                    robot,
                    (robot + robotCount - 1) % robotCount,
                    (robot + 1) % robotCount
                };

                for (int i = 0; i < 3; ++i)
                {
                    int neighbor = neighbors[i];

                    int score = signalStrength(
                        neighbor, segment);

                    if (score > bestScores[neighbor])
                    {
                        bestScores[neighbor] = score;
                        bestSegments[neighbor] = segment;
                    }
                }

                // Extend exploration based on signal strength.
                if (strength >= strongSignal)
                {
                    int extension = focusDistance;

                    if (strength >= 10)
                    {
                        extension = 50000;
                    }
                    else if (strength >= 5)
                    {
                        extension = 20000;
                    }

                    int extendedTarget = std::min(
                        maximumTarget,
                        segment + extension);

                    target = std::max(
                        target, extendedTarget);
                }
            }

            // Prevent an infinite loop.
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

        std::fill(
            bestScores.begin(), bestScores.end(), 0);

        std::fill(
            bestSegments.begin(), bestSegments.end(), 0);

        std::vector<Candidate> order;
        order.reserve(robotCount);

        // Calculate each available robot's signal strength.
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

        // Determine whether the search is finished.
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

        // Identify promising paths discovered during the layer.
        std::vector<Candidate> candidates;

        for (int robot = 0; robot < robotCount; ++robot)
        {
            if (positions[robot] >= limits[robot])
            {
                continue;
            }

            int currentScore = signalStrength(
                robot, layerEnd);

            int score = std::max(
                currentScore, bestScores[robot]);

            if (score > 0)
            {
                candidates.push_back({robot, score});
            }
        }

        // Investigate the strongest signals first.
        std::sort(candidates.begin(), candidates.end(),
            [](const Candidate &a, const Candidate &b)
            {
                if (a.score != b.score)
                {
                    return a.score > b.score;
                }

                return a.robot < b.robot;
            });

        const int maxCandidates = 3;

        int count = std::min(
            maxCandidates,
            static_cast<int>(candidates.size()));

        for (int i = 0; i < count; ++i)
        {
            int robot = candidates[i].robot;
            int score = candidates[i].score;

            int distanceAhead = focusDistance;

            if (score == 1)
            {
                distanceAhead = 2000;
            }
            else if (score == 2)
            {
                distanceAhead = 4000;
            }
            else if (score >= 10)
            {
                distanceAhead = 50000;
            }
            else if (score >= 5)
            {
                distanceAhead = 20000;
            }

            int startingSegment = std::max(
                layerEnd, bestSegments[robot]);

            int target = std::min(
                TETHER_LENGTH,
                startingSegment + distanceAhead);

            if (explore(robot, target))
            {
                return foundResult;
            }
        }
    }

    return {false, Location{}};
}
