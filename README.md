// maze.cpp
// Builds a random maze and solves it with three searches to compare them:
//   BFS - always finds the shortest route
//   DFS - finds *a* route, often a long one
//   A*  - like BFS, but guesses which way the goal is, so it checks fewer squares
//
// Compile:  g++ -std=c++17 -o maze maze.cpp
// Run:      ./maze [rows] [cols] [seed] [loop%]
// Example:  ./maze 8 16 42 8

#include <iostream>
#include <iomanip>
#include <vector>
#include <deque>
#include <queue>
#include <string>
#include <cstdlib>
#include <ctime>
using namespace std;

struct Point {
    int row, col;
    bool operator==(const Point& o) const { return row == o.row && col == o.col; }
};

struct Result {
    string name;
    vector<Point> path;           // start -> goal
    vector<vector<bool>> seen;    // squares the solver looked at
    int checked = 0;              // how many squares that was
    Result(string n, int h, int w) : name(n), seen(h, vector<bool>(w, false)) {}
};

const int DR[4] = {-1, 0, 1, 0};  // up, right, down, left
const int DC[4] = {0, 1, 0, -1};

// ---------------------------------------------------------------
// Building the maze: '#' = wall, ' ' = open. Maze cells sit on odd
// rows/columns; squares between them are walls or doorways.
// ---------------------------------------------------------------

// Random walk that knocks down walls. When stuck, back up along the trail.
void carveMaze(vector<string>& g) {
    int h = g.size(), w = g[0].size();
    vector<Point> trail = {{1, 1}};
    g[1][1] = ' ';

    while (!trail.empty()) {
        Point p = trail.back();
        vector<int> options;      // directions leading to an unopened cell
        for (int d = 0; d < 4; d++) {
            int r = p.row + DR[d] * 2, c = p.col + DC[d] * 2;
            if (r > 0 && r < h - 1 && c > 0 && c < w - 1 && g[r][c] == '#')
                options.push_back(d);
        }
        if (options.empty()) {
            trail.pop_back();
            continue;
        }
        int d = options[rand() % options.size()];
        g[p.row + DR[d]][p.col + DC[d]] = ' ';              // wall between
        g[p.row + DR[d] * 2][p.col + DC[d] * 2] = ' ';      // new cell
        trail.push_back({p.row + DR[d] * 2, p.col + DC[d] * 2});
    }
}

// The carved maze has exactly one route between any two spots. Removing
// extra walls makes loops, so there can be several routes.
void addLoops(vector<string>& g, int percent) {
    for (int r = 1; r < (int)g.size() - 1; r++)
        for (int c = 1; c < (int)g[0].size() - 1; c++)
            // (r + c) odd = a wall between two cells (not a corner post)
            if (g[r][c] == '#' && (r + c) % 2 == 1 && rand() % 100 < percent)
                g[r][c] = ' ';
}

Point goalOf(const vector<string>& g) {
    return {(int)g.size() - 2, (int)g[0].size() - 2};   // bottom-right cell
}

vector<string> makeMaze(int rows, int cols, int loopPercent) {
    vector<string> g(rows * 2 + 1, string(cols * 2 + 1, '#'));
    carveMaze(g);
    addLoops(g, loopPercent);
    return g;
}

int countOpenSquares(const vector<string>& g) {
    int count = 0;
    for (const string& line : g)
        for (char ch : line)
            if (ch == ' ') count++;
    return count;
}

// ---------------------------------------------------------------
// Solving
// ---------------------------------------------------------------

// Each solver records which square every square was reached from.
// At the goal, follow those links back to the start.
vector<Point> rebuildPath(const vector<vector<Point>>& from, Point goal) {
    vector<Point> path;
    for (Point at = goal; at.row != -1; at = from[at.row][at.col])
        path.insert(path.begin(), at);
    return path;
}

// BFS and DFS are the same loop. BFS takes the oldest square from the list
// (spreads out evenly); DFS takes the newest (dives deep).
Result solve(const vector<string>& g, Point start, Point goal, bool bfs) {
    int h = g.size(), w = g[0].size();
    Result res(bfs ? "BFS" : "DFS", h, w);
    vector<vector<Point>> from(h, vector<Point>(w, Point{-1, -1}));
    deque<Point> todo = {start};

    while (!todo.empty()) {
        Point p = bfs ? todo.front() : todo.back();
        if (bfs) todo.pop_front(); else todo.pop_back();

        if (res.seen[p.row][p.col]) continue;   // squares can be listed twice
        res.seen[p.row][p.col] = true;
        res.checked++;

        if (p == goal) {
            res.path = rebuildPath(from, goal);
            break;
        }
        for (int d = 0; d < 4; d++) {
            int r = p.row + DR[d], c = p.col + DC[d];
            if (g[r][c] == '#' || res.seen[r][c]) continue;
            if (from[r][c].row == -1) from[r][c] = p;
            todo.push_back({r, c});
        }
    }
    return res;
}

// Distance to the goal if there were no walls (rows + columns).
int guessDistance(Point p, Point goal) {
    return abs(p.row - goal.row) + abs(p.col - goal.col);
}

struct Node {
    int score;      // steps so far + guess of steps remaining
    Point where;
    bool operator>(const Node& o) const { return score > o.score; }
};

// A*: always explore the most promising square: fewest steps so far plus the
// guess to the goal. The guess never overestimates, so the path is still shortest.
Result solveAStar(const vector<string>& g, Point start, Point goal) {
    int h = g.size(), w = g[0].size();
    Result res("A*", h, w);
    vector<vector<Point>> from(h, vector<Point>(w, Point{-1, -1}));
    vector<vector<int>> stepsTaken(h, vector<int>(w, 1000000));
    priority_queue<Node, vector<Node>, greater<Node>> frontier;

    stepsTaken[start.row][start.col] = 0;
    frontier.push({guessDistance(start, goal), start});

    while (!frontier.empty()) {
        Point p = frontier.top().where;
        frontier.pop();

        if (res.seen[p.row][p.col]) continue;
        res.seen[p.row][p.col] = true;
        res.checked++;

        if (p == goal) {
            res.path = rebuildPath(from, goal);
            break;
        }
        for (int d = 0; d < 4; d++) {
            int r = p.row + DR[d], c = p.col + DC[d];
            if (g[r][c] == '#') continue;

            int newSteps = stepsTaken[p.row][p.col] + 1;
            if (newSteps < stepsTaken[r][c]) {      // found a better way here
                stepsTaken[r][c] = newSteps;
                from[r][c] = p;
                Point next = {r, c};
                frontier.push({newSteps + guessDistance(next, goal), next});
            }
        }
    }
    return res;
}

vector<Result> solveAll(const vector<string>& g, Point start, Point goal) {
    return {solve(g, start, goal, true), solve(g, start, goal, false),
            solveAStar(g, start, goal)};
}

// ---------------------------------------------------------------
// Output
// ---------------------------------------------------------------

// '.' = squares the solver looked at, '*' = the route it found
void show(vector<string> g, Point start, Point goal, const Result* res) {
    if (res != nullptr) {
        for (int r = 0; r < (int)g.size(); r++)
            for (int c = 0; c < (int)g[0].size(); c++)
                if (res->seen[r][c]) g[r][c] = '.';
        for (Point p : res->path) g[p.row][p.col] = '*';
    }
    g[start.row][start.col] = 'S';
    g[goal.row][goal.col] = 'G';
    for (const string& line : g) cout << line << "\n";
}

void printTable(const vector<string>& names, const vector<double>& steps,
                const vector<double>& checked, double openSquares) {
    cout << left << setw(8) << "Solver" << setw(12) << "Steps"
         << setw(12) << "Checked" << "Of maze\n";
    cout << string(40, '-') << "\n" << fixed << setprecision(1);
    for (int s = 0; s < (int)names.size(); s++)
        cout << left << setw(8) << names[s] << setw(12) << steps[s]
             << setw(12) << checked[s] << 100 * checked[s] / openSquares << "%\n";
}

// ---------------------------------------------------------------
// Putting it together
// ---------------------------------------------------------------

void runMaze(int rows, int cols, int seed, int loops) {
    srand(seed);
    vector<string> g = makeMaze(rows, cols, loops);
    Point start = {1, 1}, goal = goalOf(g);

    cout << "Maze " << rows << "x" << cols << ", seed " << seed << ", "
         << loops << "% loops\n\n";
    show(g, start, goal, nullptr);

    vector<Result> results = solveAll(g, start, goal);
    vector<string> names;
    vector<double> steps, checked;
    for (const Result& res : results) {
        names.push_back(res.name);
        cout << "\n" << res.name << ":\n";
        show(g, start, goal, &res);
        steps.push_back(res.path.size() - 1);
        checked.push_back(res.checked);
    }
    cout << "\n";
    printTable(names, steps, checked, countOpenSquares(g));
}

int main(int argc, char* argv[]) {
    int rows = 8, cols = 16, seed = time(NULL), loops = 8;

    if (argc > 1) rows = atoi(argv[1]);
    if (argc > 2) cols = atoi(argv[2]);
    if (argc > 3) seed = atoi(argv[3]);
    if (argc > 4) loops = atoi(argv[4]);

    if (rows < 2 || cols < 2 || rows > 60 || cols > 60 || loops < 0 || loops > 100) {
        cout << "rows/cols must be 2-60, loop% 0-100\n";
        return 1;
    }

    runMaze(rows, cols, seed, loops);
    return 0;
}
