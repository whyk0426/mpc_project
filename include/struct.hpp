#ifndef STRUCT_HPP
#define STRUCT_HPP

struct Position
{
    double x = 0.0;
    double y = 0.0;

    bool operator==(const Position &other) const
    {
        return ((x == other.x) && (y == other.y));
    }
};

struct State
{
    Position position = {0.0, 0.0};
    double theta = 0.0;
};

struct CmdVel
{
    double linear_velocity = 0.0;
    double angular_velocity = 0.0;
};

struct Waypoint
{
    int node_id = -1;
    State pose = {0.0, 0.0, 0.0};

    Waypoint(int node_id, State pose)
        : node_id(node_id), pose(pose) {}
};

struct Edge
{
    Position control0; // = {0.0, 0.0};
    Position control1; // = {0.0, 0.0};
    Position control2; // = {0.0, 0.0};
    Position control3; // = {0.0, 0.0};

    Edge(Position c0, Position c1, Position c2, Position c3)
        : control0(c0), control1(c1), control2(c2), control3(c3) {}
};

#endif