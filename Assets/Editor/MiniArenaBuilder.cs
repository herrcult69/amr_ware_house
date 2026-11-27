using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// XStack Mini 6 x 3 m arena (task mini-arena6; replaces the dorm-room arena). Builds the Mini_* part prefabs, the
// Mini_Arena scene and the ROS geometry file from the constants below. Re-runnable; overwrites only its own Mini_*
// prefabs, Mini_Arena.unity, Mini_*.mat and config/arena_mini_geometry.yaml (ROS repo).
//   Unity -batchmode -nographics -quit -executeMethod MiniArenaBuilder.Build -logFile <log> [-geometryFile <yaml>]
// Then re-export the locations: RosLocationExport.ExportBatch -rosExportScene Assets/Scenes/Mini_Arena.unity ...
//
// Coordinates. Layout constants are in the ROS map frame: origin = robot spawn (drive_centre), +x along the arena
// (robot forward at the spawn), +y left. Unity arena frame: near-left floor corner at the Unity origin,
// ax = Unity X across the arena (toward the right wall), ay = Unity Z along it, Y up:
//   ax = START_X - map_y,  ay = START_Y + map_x      (U() below)
// PlanarOdometryPublisher, RosLocationExport and gmapping all take the spawn as the map origin.
public static class MiniArenaBuilder
{
    // ---- Arena (metres). ----
    public const float ARENA_L = 6.0f;      // inner length along map x
    public const float ARENA_W = 3.0f;      // inner width along map y (walls at y = +-ARENA_W / 2)
    public const float NEAR_WALL_X = -0.50f;                    // near wall inner face (map x); spawn 0.5 m in front of it
    public const float FAR_WALL_X = NEAR_WALL_X + ARENA_L;      // 5.50
    public const float WALL_H = 0.20f;      // foam-board panels, above the 77.5 mm scan plane
    public const float WALL_T = 0.005f;     // foam-board thickness, outside the arena
    public const float PANEL_L = 0.60f;     // one panel; walls are tiled with these
    public const float SCAN_Z = 0.0775f;    // lidar scan plane height (geometry file: in_scan flag)

    // ---- Layout (map frame). ----
    public const float RACK_A_Y = 0.00f;    // Rack A (3 bays) centre y, against the far wall, open side toward -x
    public const float RACK_B_X = 4.10f;    // Rack B (2 bays) centre x, against the right wall (y = -1.5), open side toward +y
    public const float STATION_X = 0.30f;   // station centre x, against the left wall (y = +1.5), front face toward -y
    public const float BOX1_X = 1.80f, BOX1_Y = 0.50f;   // static box mid-left: 0.90 m passage to the left wall
    public const float BOX2_X = 3.40f, BOX2_Y = 1.20f;   // static box by the left wall: 0.20 m gap = closed to the robot
    public const float STATIC_BOX_SIZE = 0.20f;
    public const float OBSTACLE_X = 2.60f;                // walker crossing lane (map x); walks y +HALF_RUN -> -HALF_RUN
    public const float OBSTACLE_HALF_RUN = 1.35f, OBSTACLE_SPEED = 0.30f, OBSTACLE_PAUSE = 1.0f;
    public const float START_X = ARENA_W / 2f, START_Y = -NEAR_WALL_X;   // spawn in the Unity arena frame, facing +ay

    // ---- Layout rules (CheckLayout, run on the built colliders before the scene is saved). ----
    public const float TURN_CLEAR = 0.36f;  // spawn / dock stage / approach pose -> any solid (footprint turn radius 0.293)
    public const float AISLE_MIN = 0.90f;   // any gap the robot can drive through
    public const float GAP_CLOSED = 0.25f;  // narrower than the footprint (0.23 + padding): closed, allowed
    // Robot drive_centre from the object centre along the dock heading (mission_mini.yaml): dock stop 0.19,
    // stage = + standoff 0.45, approach = stage + 0.30.
    public const float STAGE_D = 0.64f, APPROACH_D = 0.94f;

    // ---- Parts (metres). ----
    public const float PALLET_W = 0.200f, PALLET_D = 0.175f, PALLET_H = 0.040f, DECK_T = 0.010f;
    // Pockets: forks 25 wide at +-60 (outer span 145) + 5 mm per side -> two 35 mm pockets spanning 155 mm.
    public const float POCKET_W = 0.035f, POCKET_SPAN = 0.155f;
    public const float LOAD_W = 0.175f, LOAD_D = 0.150f, LOAD_H = 0.050f;
    public const float PALLET_MASS = 0.06f, LOAD_MASS = 0.10f;
    public const float POST = 0.030f, BAY_PITCH = 0.25f, RACK_DEPTH = 0.20f, POST_H = 0.25f;
    public const float LEG_OFFSET = 0.10f;              // post front face -> pallet centre
    public const float TIER1_BASE = 0.020f, TIER2_BASE = 0.128f, SHELF_T = 0.003f;
    public const float FLOOR_RUNNER_W = 0.020f;          // tier-1 runners under the pallet side runners
    public const float STATION_W = 0.30f, STATION_D = 0.20f, STATION_H = 0.12f;
    public const float OBSTACLE_D = 0.10f, OBSTACLE_H = 0.20f;
    // Walker yields (HumanWalker.yieldToObstacles): stops this far short of anything in its path, resumes after the
    // path stayed clear this long. Small on purpose: velocity_gate must keep the robot off the walker, not the walker.
    public const float OBSTACLE_YIELD_GAP = 0.02f, OBSTACLE_YIELD_WAIT = 1.0f;
    public const float OBSTACLE_YIELD_TURN_BACK = 3.0f;    // still blocked after this: walk back (robot may be waiting too)

    // Loaded bays: {bay, tier}. Tier 1 or 2. Same as the dorm arena, so package_1..6 keep their bays.
    static readonly int[,] RackALoads = { { 0, 1 }, { 0, 2 }, { 1, 1 }, { 2, 2 } };
    static readonly int[,] RackBLoads = { { 0, 1 }, { 1, 2 } };

    const string PrefabDir = "Assets/Prefabs";
    public const string ScenePath = "Assets/Scenes/Mini_Arena.unity";
    const string MaterialDir = "Assets/Materials";
    static readonly string GeometryFile = Path.GetFullPath(Path.Combine(Application.dataPath,
        "../../../CollaborativeAMRStockerization/catkin_ws/src/amr_navigation/config/arena_mini_geometry.yaml"));

    static Material matWall, matRack, matPallet, matLoad, matStation, matObstacle, matFloor;

    // Map frame (x, y) + height -> Unity position.
    public static Vector3 U(float x, float y, float h = 0f) => new Vector3(START_X - y, h, START_Y + x);

    [MenuItem("Tools/AMR/Build Mini Arena (prefabs + scene)")]
    public static void Build()
    {
        matWall = GetMaterial("Mini_Wall", new Color(0.92f, 0.92f, 0.90f));
        matRack = GetMaterial("Mini_Rack", new Color(0.80f, 0.80f, 0.82f));
        matPallet = GetMaterial("Mini_Pallet", new Color(0.85f, 0.75f, 0.55f));
        matLoad = GetMaterial("Mini_Load", new Color(0.90f, 0.90f, 0.88f));
        matStation = GetMaterial("Mini_Station", new Color(0.75f, 0.85f, 0.80f));
        matObstacle = GetMaterial("Mini_Obstacle", new Color(0.85f, 0.30f, 0.25f));
        matFloor = GetMaterial("Mini_Floor", new Color(0.55f, 0.50f, 0.45f));

        var pallet = SavePrefab(MakePallet(), "Mini_Pallet");
        var rack3 = SavePrefab(MakeRack("Mini_Rack3", 3), "Mini_Rack3");
        var rack2 = SavePrefab(MakeRack("Mini_Rack2", 2), "Mini_Rack2");
        var station = SavePrefab(MakeStation(), "Mini_Station");
        var panel = SavePrefab(MakePanel(), "Mini_WallPanel");
        var obstacle = SavePrefab(MakeObstacle(), "Mini_Obstacle");
        var robot = AssetDatabase.LoadAssetAtPath<GameObject>(XStackMiniImport.PrefabPath);
        if (robot == null) throw new System.InvalidOperationException("Run XStackMiniImport.Build first: " + XStackMiniImport.PrefabPath);

        var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
        // Camera: screen right = map +x, screen up = map +y (the RViz top view), tilted 15 deg.
        var cam = Object.FindObjectOfType<Camera>();
        cam.transform.rotation = Quaternion.Euler(75f, -90f, 0f);
        cam.transform.position = new Vector3(ARENA_W / 2f + 4.2f / Mathf.Tan(75f * Mathf.Deg2Rad), 4.2f, ARENA_L / 2f);
        cam.nearClipPlane = 0.02f;

        var floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
        floor.name = "Floor";
        floor.transform.position = new Vector3(ARENA_W / 2f, -0.01f, ARENA_L / 2f);
        floor.transform.localScale = new Vector3(ARENA_W + 1f, 0.02f, ARENA_L + 1f);
        floor.GetComponent<Renderer>().sharedMaterial = matFloor;
        floor.isStatic = true;
        // Collider: one flat triangle covering the whole floor, top at y 0, instead of the cube's box. Against a box
        // floor the drive wheels (small convex hulls) slipped by a position-dependent amount in in-place spins
        // (wheel odom vs ground truth -2.5% .. +3.7% depending on where the robot spun); a 2-triangle quad was fine
        // except where the wheels crossed its internal diagonal edge (+1.6%). One triangle has no edge under the floor.
        // MiniOdomDiag, Unity brief #6.
        Object.DestroyImmediate(floor.GetComponent<BoxCollider>());
        var floorCollider = new GameObject("Floor_Collider");
        floorCollider.AddComponent<MeshCollider>().sharedMesh = FloorTriangle(-0.5f, ARENA_W + 0.5f, -0.5f, ARENA_L + 0.5f);
        floorCollider.isStatic = true;

        // Walls: panels tiled along each side, inner face on the arena boundary.
        var walls = new GameObject("Walls").transform;
        TileWall(panel, walls, "Near", new Vector3(0, 0, -WALL_T / 2f), Vector3.right, ARENA_W);
        TileWall(panel, walls, "Far", new Vector3(0, 0, ARENA_L + WALL_T / 2f), Vector3.right, ARENA_W);
        TileWall(panel, walls, "Left", new Vector3(-WALL_T / 2f, 0, 0), Vector3.forward, ARENA_L);
        TileWall(panel, walls, "Right", new Vector3(ARENA_W + WALL_T / 2f, 0, 0), Vector3.forward, ARENA_L);
        // Corner pieces (the printed clips): close the WALL_T x WALL_T gap where two walls meet.
        foreach (var c in new[] { new Vector2(0, 0), new Vector2(ARENA_W, 0), new Vector2(0, ARENA_L), new Vector2(ARENA_W, ARENA_L) })
        {
            float cx = c.x + (c.x > 0 ? WALL_T / 2f : -WALL_T / 2f), cz = c.y + (c.y > 0 ? WALL_T / 2f : -WALL_T / 2f);
            Box(walls, "Wall_Corner_" + c.x.ToString("0.00") + "_" + c.y.ToString("0.00"), new Vector3(cx, WALL_H / 2f, cz), new Vector3(WALL_T, WALL_H, WALL_T), matWall);
        }

        // Racks: local +Z faces the aisle; pallet centres on the rack's local z = 0 line.
        var racks = new GameObject("Racks").transform;
        var pallets = new GameObject("Pallets").transform;
        var rackA = Place(rack3, racks, "Mini_Rack3_A", U(FAR_WALL_X - RACK_DEPTH / 2f, RACK_A_Y), 180f);
        LoadRack(pallet, pallets, rackA.transform, "A", 3, RackALoads);
        var rackB = Place(rack2, racks, "Mini_Rack2_B", U(RACK_B_X, -ARENA_W / 2f + RACK_DEPTH / 2f), 270f);
        LoadRack(pallet, pallets, rackB.transform, "B", 2, RackBLoads);

        // Station: root pivot on the top face (export height = deposit height), local +Z = front face (map -y).
        Place(station, null, "Mini_Station", U(STATION_X, ARENA_W / 2f - STATION_D / 2f, STATION_H), 90f);

        var boxes = new GameObject("Static_Boxes").transform;
        StaticBox(boxes, "Static_Box_1", BOX1_X, BOX1_Y);
        StaticBox(boxes, "Static_Box_2", BOX2_X, BOX2_Y);

        // Walker: starts at the left end of its lane and walks toward the right wall (+ax = map -y).
        var walker = Place(obstacle, null, "Mini_Obstacle", U(OBSTACLE_X, OBSTACLE_HALF_RUN), 0f).GetComponent<HumanWalker>();
        walker.pathEnd = new Vector3(2f * OBSTACLE_HALF_RUN, 0, 0);
        walker.speed = OBSTACLE_SPEED;
        walker.pauseTime = OBSTACLE_PAUSE;
        PrefabUtility.RecordPrefabInstancePropertyModifications(walker);

        // Robot: the xstack_mini root origin coincides with drive_centre (wheel axle on the floor).
        var robotInstance = Place(robot, null, "xstack_mini", U(0f, 0f), 0f);

        // Player options + ground truth. Its spawn = the saved drive_centre pose = ROS map origin.
        var spawn = robotInstance.GetComponentsInChildren<Transform>(true).Single(t => t.name == "drive_centre");
        var simArgs = new GameObject("MiniSimArgs").AddComponent<MiniSimArgs>();
        simArgs.gameObject.AddComponent<MiniGroundTruthMonitor>();   // /ground_truth/pallets + /ground_truth/fork_contacts
        simArgs.spawnPosition = spawn.position;
        simArgs.spawnYaw = spawn.eulerAngles.y;

        Physics.SyncTransforms();
        var solids = CollectSolids(robotInstance.transform, walker.transform, spawn);
        CheckLayout(solids, spawn);

        EditorSceneManager.SaveScene(scene, ScenePath);
        AssetDatabase.SaveAssets();
        Debug.Log("[MiniArenaBuilder] Saved " + ScenePath + " (" + ARENA_L + " x " + ARENA_W + " m)");
        WriteGeometry(solids, walker.transform, spawn);
    }

    static void StaticBox(Transform parent, string name, float x, float y)
    {
        var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = name;
        box.transform.SetParent(parent, false);
        box.transform.position = U(x, y, STATIC_BOX_SIZE / 2f);
        box.transform.localScale = Vector3.one * STATIC_BOX_SIZE;
        box.GetComponent<Renderer>().sharedMaterial = matWall;
        box.isStatic = true;
    }

    // ---- Solids in the map frame (from the built BoxColliders; every part is axis aligned) ----

    struct Solid { public string group, obj, part; public float x0, x1, y0, y1, z0, z1; public bool InScan => z0 < SCAN_Z && z1 > SCAN_Z; }

    static readonly string[] Containers = { "Walls", "Racks", "Pallets", "Static_Boxes" };

    static List<Solid> CollectSolids(Transform robot, Transform walker, Transform spawn)
    {
        Quaternion inv = Quaternion.Inverse(Quaternion.Euler(0f, spawn.eulerAngles.y, 0f));
        var list = new List<Solid>();
        foreach (var root in spawn.gameObject.scene.GetRootGameObjects())
            foreach (var col in root.GetComponentsInChildren<BoxCollider>(true))
            {
                Transform t = col.transform;
                if (t.IsChildOf(robot) || t.IsChildOf(walker)) continue;
                var s = new Solid { x0 = float.MaxValue, x1 = float.MinValue, y0 = float.MaxValue, y1 = float.MinValue, z0 = float.MaxValue, z1 = float.MinValue };
                for (int i = 0; i < 8; i++)
                {
                    var corner = col.center + Vector3.Scale(col.size / 2f, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1));
                    Vector3 w = t.TransformPoint(corner), r = inv * (w - spawn.position);
                    float mx = r.z, my = -r.x;   // ROS (x, y) = (Unity z, -Unity x)
                    s.x0 = Mathf.Min(s.x0, mx); s.x1 = Mathf.Max(s.x1, mx);
                    s.y0 = Mathf.Min(s.y0, my); s.y1 = Mathf.Max(s.y1, my);
                    s.z0 = Mathf.Min(s.z0, w.y); s.z1 = Mathf.Max(s.z1, w.y);
                }
                // group = scene root (Walls, Racks, Pallets, Static_Boxes: containers; Mini_Station: the object itself)
                s.group = root.name;
                Transform o = t;
                while (o.parent != null && o.parent != root.transform) o = o.parent;
                s.obj = Containers.Contains(root.name) ? o.name : root.name;
                s.part = t.name;
                list.Add(s);
            }
        return list;
    }

    static float Dist(Solid s, Vector2 p)
    {
        float dx = Mathf.Max(s.x0 - p.x, 0f, p.x - s.x1), dy = Mathf.Max(s.y0 - p.y, 0f, p.y - s.y1);
        return Mathf.Sqrt(dx * dx + dy * dy);
    }

    // Dock heading of a pallet / station, as RosLocationExport picks it: the local axis pointing most toward the spawn.
    static Vector2 DockDir(Transform obj, Vector3[] axes, Transform spawn)
    {
        Vector3 toSpawn = spawn.position - obj.position;
        Vector3 d = axes.OrderByDescending(a => Vector3.Dot(a, toSpawn)).First();
        return new Vector2(d.z, -d.x);
    }

    static Vector2 MapXY(Vector3 unity, Transform spawn)
    {
        Vector3 r = Quaternion.Inverse(Quaternion.Euler(0f, spawn.eulerAngles.y, 0f)) * (unity - spawn.position);
        return new Vector2(r.z, -r.x);
    }

    // Fails the build (scene not saved) if a pose the robot turns at is closer than TURN_CLEAR to any solid, or a
    // passage is between closed (GAP_CLOSED) and AISLE_MIN wide.
    static void CheckLayout(List<Solid> solids, Transform spawn)
    {
        var errors = new List<string>();
        var poses = new List<(string name, Vector2 p)> { ("spawn", Vector2.zero) };
        foreach (var deck in Object.FindObjectsOfType<Transform>().Where(t => t.name == "TopDeck" && t.parent != null && t.parent.name.StartsWith("Mini_Pallet")))
        {
            Vector2 c = MapXY(deck.position, spawn), d = DockDir(deck, new[] { deck.forward, -deck.forward }, spawn);
            poses.Add((deck.parent.name + " stage", c + d * STAGE_D));
            poses.Add((deck.parent.name + " approach", c + d * APPROACH_D));
        }
        var st = GameObject.Find("Mini_Station").transform;
        Vector2 sc = MapXY(st.position, spawn), sd = DockDir(st, new[] { st.right, -st.right, st.forward, -st.forward }, spawn);
        poses.Add(("station stage", sc + sd * STAGE_D));
        poses.Add(("station approach", sc + sd * APPROACH_D));
        var report = new StringBuilder("[MiniArenaBuilder] turning clearance (need >= " + TURN_CLEAR + "):");
        foreach (var (name, p) in poses)
        {
            var nearest = solids.OrderBy(s => Dist(s, p)).First();
            float d = Dist(nearest, p);
            report.AppendFormat(CultureInfo.InvariantCulture, "\n  {0} ({1:0.000}, {2:0.000}): {3:0.000} to {4}/{5}", name, p.x, p.y, d, nearest.obj, nearest.part);
            if (d < TURN_CLEAR) errors.Add(name + " clearance " + d.ToString("0.000", CultureInfo.InvariantCulture) + " to " + nearest.obj);
        }

        // Passages: gap between each free-standing object (boxes, racks, station) and every other solid, measured
        // across the gap; pieces of the same object and touching pieces (gap ~0) are skipped.
        // Pallets sit inside their racks and are left out.
        var objects = solids.Where(s => s.group != "Walls" && s.group != "Pallets").GroupBy(s => s.obj).ToList();
        var outlines = solids.Where(s => s.group == "Walls" && !s.obj.StartsWith("Wall_Corner")).GroupBy(Side).Select(g => (key: "wall " + g.Key, s: Hull(g)))
            .Concat(objects.Select(g => (key: g.Key, s: Hull(g)))).ToList();
        report.Append("\n[MiniArenaBuilder] passages (need >= " + AISLE_MIN + " or <= " + GAP_CLOSED + "):");
        for (int i = 0; i < outlines.Count; i++)
            for (int j = i + 1; j < outlines.Count; j++)
            {
                var a = outlines[i].s; var b = outlines[j].s;
                if (outlines[i].key.StartsWith("wall") && outlines[j].key.StartsWith("wall")) continue;
                float gx = Mathf.Max(a.x0 - b.x1, b.x0 - a.x1), gy = Mathf.Max(a.y0 - b.y1, b.y0 - a.y1);
                // A passage only where the two face each other (overlap along the other axis) with a real gap.
                float gap = gx > 0 && gy < 0 ? gx : gy > 0 && gx < 0 ? gy : -1f;
                if (gap <= 0.001f) continue;
                string ka = outlines[i].key, kb = outlines[j].key, key = ka + " | " + kb;
                bool ok = gap >= AISLE_MIN - 1e-4f || gap <= GAP_CLOSED;
                // Dead-end pockets along a wall (object touching that wall, gap to the perpendicular wall) are not passages.
                if (!ok && (ka.StartsWith("wall") || kb.StartsWith("wall")) && TouchesWall(ka.StartsWith("wall") ? b : a)) ok = true;
                report.AppendFormat(CultureInfo.InvariantCulture, "\n  {0}: {1:0.000}{2}", key, gap, ok ? "" : "  FAIL");
                if (!ok) errors.Add("passage " + key + " " + gap.ToString("0.000", CultureInfo.InvariantCulture));
            }

        // Walker lane: free of every solid by 5 cm.
        for (float y = -OBSTACLE_HALF_RUN; y <= OBSTACLE_HALF_RUN + 1e-4f; y += 0.05f)
        {
            float d = solids.Where(s => s.group != "Walls").Min(s => Dist(s, new Vector2(OBSTACLE_X, y)));
            if (d < OBSTACLE_D / 2f + 0.05f) { errors.Add("walker lane blocked at y " + y.ToString("0.00", CultureInfo.InvariantCulture)); break; }
        }
        Debug.Log(report.ToString());
        if (errors.Count > 0) throw new System.InvalidOperationException("Mini_Arena layout: " + string.Join("; ", errors));
    }

    static Solid Hull(IEnumerable<Solid> parts)
    {
        var l = parts.ToList();
        return new Solid { x0 = l.Min(s => s.x0), x1 = l.Max(s => s.x1), y0 = l.Min(s => s.y0), y1 = l.Max(s => s.y1), z0 = l.Min(s => s.z0), z1 = l.Max(s => s.z1) };
    }

    static bool TouchesWall(Solid s) =>
        s.x0 <= NEAR_WALL_X + 0.01f || s.x1 >= FAR_WALL_X - 0.01f || s.y0 <= -ARENA_W / 2f + 0.01f || s.y1 >= ARENA_W / 2f - 0.01f;

    static string Side(Solid s) =>
        s.x1 <= NEAR_WALL_X + 1e-3f ? "near" : s.x0 >= FAR_WALL_X - 1e-3f ? "far" : s.y0 >= ARENA_W / 2f - 1e-3f ? "left" : "right";

    // config/arena_mini_geometry.yaml (ROS repo, LF): every solid of the built scene in the map frame, for the
    // reference map and scan checks. Path override: -geometryFile <yaml>.
    static void WriteGeometry(List<Solid> solids, Transform walker, Transform spawn)
    {
        string[] args = System.Environment.GetCommandLineArgs();
        int ai = System.Array.IndexOf(args, "-geometryFile");
        string file = ai >= 0 && ai + 1 < args.Length ? Path.GetFullPath(args[ai + 1]) : GeometryFile;
        if (!Directory.Exists(Path.GetDirectoryName(file))) { Debug.LogWarning("[MiniArenaBuilder] No directory for " + file + ": geometry not written."); return; }
        string F(float v) => v.ToString("0.0000", CultureInfo.InvariantCulture);
        Vector2 w0 = MapXY(walker.position, spawn), w1 = MapXY(walker.position + walker.GetComponent<HumanWalker>().pathEnd, spawn);
        var sb = new StringBuilder();
        sb.AppendLine("# Generated by Unity MiniArenaBuilder.Build from the built Mini_Arena colliders. Re-run the builder, do not hand-edit.");
        sb.AppendLine("# ROS map frame (origin = robot spawn drive_center, +x along the arena, +y left), metres. Every solid is an");
        sb.AppendLine("# axis-aligned box [x_min, x_max, y_min, y_max, z_min, z_max] (z = height above the floor). in_scan: the box");
        sb.AppendLine("# crosses the lidar plane (scan_z); tier-1 floor runners, the tier-2 shelf and tier-2 pallets do not.");
        sb.AppendLine("# obj = scene object (pallets: the locations_mini_arena.yaml unity name without \"Pallets/\").");
        sb.AppendLine("frame: map");
        sb.AppendLine("scan_z: " + F(SCAN_Z));
        sb.AppendLine("arena: {x_min: " + F(NEAR_WALL_X) + ", x_max: " + F(FAR_WALL_X) + ", y_min: " + F(-ARENA_W / 2f) + ", y_max: " + F(ARENA_W / 2f) +
                      ", wall_height: " + F(WALL_H) + ", wall_thickness: " + F(WALL_T) + "}");
        sb.AppendLine("spawn: {x: 0.0000, y: 0.0000, yaw: 0.0}");
        sb.AppendLine("walker: {x: " + F(w0.x) + ", y_start: " + F(w0.y) + ", y_end: " + F(w1.y) + ", diameter: " + F(OBSTACLE_D) + ", height: " + F(OBSTACLE_H) +
                      ", speed: " + F(OBSTACLE_SPEED) + ", pause: " + F(OBSTACLE_PAUSE) + "}");
        foreach (var (key, group) in new[] { ("walls", "Walls"), ("racks", "Racks"), ("station", "Mini_Station"), ("boxes", "Static_Boxes"), ("pallets", "Pallets") })
        {
            sb.AppendLine(key + ":");
            foreach (var s in solids.Where(s => s.group == group).OrderBy(s => s.obj).ThenBy(s => s.part))
                sb.AppendLine("  - {obj: " + s.obj + ", part: " + s.part + ", box: [" + F(s.x0) + ", " + F(s.x1) + ", " + F(s.y0) + ", " + F(s.y1) + ", " +
                              F(s.z0) + ", " + F(s.z1) + "], in_scan: " + (s.InScan ? "true" : "false") + "}");
        }
        File.WriteAllText(file, sb.ToString().Replace("\r\n", "\n"));
        Debug.Log("[MiniArenaBuilder] " + solids.Count + " solids -> " + file);
    }

    static float RackLength(int bays) => bays * BAY_PITCH + POST;

    static GameObject Place(GameObject prefab, Transform parent, string name, Vector3 position, float yaw)
    {
        var go = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
        go.name = name;
        if (parent != null) go.transform.SetParent(parent, false);
        go.transform.SetPositionAndRotation(position, Quaternion.Euler(0, yaw, 0));
        PrefabUtility.RecordPrefabInstancePropertyModifications(go);
        PrefabUtility.RecordPrefabInstancePropertyModifications(go.transform);
        return go;
    }

    static void TileWall(GameObject panel, Transform parent, string side, Vector3 start, Vector3 along, float length)
    {
        int n = Mathf.CeilToInt(length / PANEL_L - 1e-4f);
        float yaw = along == Vector3.right ? 0f : 90f;
        for (int i = 0; i < n; i++)
        {
            // Last panel may be shorter after re-measuring: scale it along its length.
            float l = Mathf.Min(PANEL_L, length - i * PANEL_L);
            var p = Place(panel, parent, "Wall_" + side + "_" + i, start + along * (i * PANEL_L + l / 2f), yaw);
            if (l < PANEL_L - 1e-4f)
            {
                p.transform.localScale = new Vector3(l / PANEL_L, 1, 1);
                PrefabUtility.RecordPrefabInstancePropertyModifications(p.transform);
            }
        }
    }

    static void LoadRack(GameObject pallet, Transform parent, Transform rack, string id, int bays, int[,] loads)
    {
        for (int i = 0; i < loads.GetLength(0); i++)
        {
            int bay = loads[i, 0], tier = loads[i, 1];
            float bx = (bay - (bays - 1) / 2f) * BAY_PITCH;
            float h = tier == 1 ? TIER1_BASE : TIER2_BASE;
            Vector3 pos = rack.TransformPoint(new Vector3(bx, h, 0f));
            // Pallet local Z (fork entry axis) along the rack depth, so the pockets open to the aisle.
            Place(pallet, parent, "Mini_Pallet_" + id + (bay + 1) + "_T" + tier, pos, rack.eulerAngles.y);
        }
    }

    // ---- Part prefabs ----

    // Root pivot = pallet bottom centre (export height = base height); forks enter along local Z.
    // Children: three runners with two 35 mm fork pockets, TopDeck (RosLocationExport key), LoadBox.
    static GameObject MakePallet()
    {
        var root = new GameObject("Mini_Pallet");
        var rb = root.AddComponent<Rigidbody>();
        root.AddComponent<MiniContactOffset>();   // 2 mm instead of 10 mm: no phantom fork contacts (brief #5)
        rb.mass = PALLET_MASS + LOAD_MASS;
        rb.interpolation = RigidbodyInterpolation.None;
        float runnerH = PALLET_H - DECK_T;
        float sideW = (PALLET_W - POCKET_SPAN) / 2f;                 // 22.5 mm
        float centreW = POCKET_SPAN - 2f * POCKET_W;                  // 85 mm
        Box(root.transform, "Runner_L", new Vector3(-(PALLET_W - sideW) / 2f, runnerH / 2f, 0), new Vector3(sideW, runnerH, PALLET_D), matPallet);
        Box(root.transform, "Runner_C", new Vector3(0, runnerH / 2f, 0), new Vector3(centreW, runnerH, PALLET_D), matPallet);
        Box(root.transform, "Runner_R", new Vector3((PALLET_W - sideW) / 2f, runnerH / 2f, 0), new Vector3(sideW, runnerH, PALLET_D), matPallet);
        Box(root.transform, "TopDeck", new Vector3(0, runnerH + DECK_T / 2f, 0), new Vector3(PALLET_W, DECK_T, PALLET_D), matPallet);
        // Load box centred on the deck: front face 75 mm from the pallet centre (load_face_offset).
        Box(root.transform, "LoadBox", new Vector3(0, PALLET_H + LOAD_H / 2f, 0), new Vector3(LOAD_W, LOAD_H, LOAD_D), matLoad);
        return root;
    }

    // Root = floor, rack centre; local +Z = open front (aisle side). Posts front and back at each bay boundary,
    // tier-1 floor runners under each bay's pallet side runners, tier-2 shelf on top of which tier-2 pallets sit.
    static GameObject MakeRack(string name, int bays)
    {
        var root = new GameObject(name);
        float length = RackLength(bays);
        root.AddComponent<MiniContactOffset>();   // 2 mm: shelf/posts vs forks and pallets (brief #5)
        float postZ = LEG_OFFSET - POST / 2f;   // front face of the front posts at +LEG_OFFSET
        for (int i = 0; i <= bays; i++)
        {
            float x = (i - bays / 2f) * BAY_PITCH;
            Box(root.transform, "Post_F" + i, new Vector3(x, POST_H / 2f, postZ), new Vector3(POST, POST_H, POST), matRack);
            Box(root.transform, "Post_B" + i, new Vector3(x, POST_H / 2f, -postZ), new Vector3(POST, POST_H, POST), matRack);
        }
        float runnerX = (PALLET_W - FLOOR_RUNNER_W) / 2f;
        for (int b = 0; b < bays; b++)
        {
            float bx = (b - (bays - 1) / 2f) * BAY_PITCH;
            foreach (float s in new[] { -1f, 1f })
                Box(root.transform, "Tier1Runner_" + b + (s < 0 ? "L" : "R"), new Vector3(bx + s * runnerX, TIER1_BASE / 2f, 0),
                    new Vector3(FLOOR_RUNNER_W, TIER1_BASE, RACK_DEPTH - 2f * POST), matRack);
        }
        Box(root.transform, "Tier2Shelf", new Vector3(0, TIER2_BASE - SHELF_T / 2f, 0), new Vector3(length, SHELF_T, RACK_DEPTH), matRack);
        return root;
    }

    // Root pivot = top-face centre (export height = deposit height 0.12); local +Z = flat front face, 0.30 wide.
    static GameObject MakeStation()
    {
        var root = new GameObject("Mini_Station");
        Box(root.transform, "Body", new Vector3(0, -STATION_H / 2f, 0), new Vector3(STATION_W, STATION_H, STATION_D), matStation);
        return root;
    }

    // One 0.6 x 0.2 m foam-board panel; root = bottom centre, length along local X.
    static GameObject MakePanel()
    {
        var root = new GameObject("Mini_WallPanel");
        Box(root.transform, "Board", new Vector3(0, WALL_H / 2f, 0), new Vector3(PANEL_L, WALL_H, WALL_T), matWall);
        return root;
    }

    // 10 cm cylinder walking back and forth (HumanWalker, kinematic). Default layer so the scan sees it.
    static GameObject MakeObstacle()
    {
        var root = new GameObject("Mini_Obstacle");
        var rb = root.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;
        var walker = root.AddComponent<HumanWalker>();
        walker.speed = OBSTACLE_SPEED;
        walker.pauseTime = OBSTACLE_PAUSE;
        walker.yieldToObstacles = true;
        walker.yieldClearance = OBSTACLE_YIELD_GAP;
        walker.yieldResumeDelay = OBSTACLE_YIELD_WAIT;
        walker.yieldTurnBackAfter = OBSTACLE_YIELD_TURN_BACK;
        walker.pathEnd = new Vector3(2f * OBSTACLE_HALF_RUN, 0, 0);
        var body = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        body.name = "Body";
        Object.DestroyImmediate(body.GetComponent<Collider>());
        body.AddComponent<CapsuleCollider>(); // primitive default: r 0.5, h 2 -> scaled below
        body.transform.SetParent(root.transform, false);
        body.transform.localPosition = new Vector3(0, OBSTACLE_H / 2f, 0);
        body.transform.localScale = new Vector3(OBSTACLE_D, OBSTACLE_H / 2f, OBSTACLE_D);
        body.GetComponent<Renderer>().sharedMaterial = matObstacle;
        return root;
    }

    static void Box(Transform parent, string name, Vector3 centre, Vector3 size, Material mat)
    {
        var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
        go.name = name;
        go.layer = 0;
        go.transform.SetParent(parent, false);
        go.transform.localPosition = centre;
        go.transform.localScale = size;
        go.GetComponent<Renderer>().sharedMaterial = mat;
    }

    static GameObject SavePrefab(GameObject root, string name)
    {
        string path = PrefabDir + "/" + name + ".prefab";
        var prefab = PrefabUtility.SaveAsPrefabAsset(root, path, out bool ok);
        Object.DestroyImmediate(root);
        if (!ok) throw new System.InvalidOperationException("Saving " + path + " failed.");
        return prefab;
    }

    // One upward-facing triangle (y = 0) containing the rectangle [x0, x1] x [z0, z1], saved next to the materials:
    // base 3 widths along z0, apex at z0 + 2 lengths (its sides pass half a width outside the far corners).
    static Mesh FloorTriangle(float x0, float x1, float z0, float z1)
    {
        float w = x1 - x0, l = z1 - z0, cx = (x0 + x1) / 2f;
        string path = MaterialDir + "/Mini_FloorTriangle.asset";
        var mesh = AssetDatabase.LoadAssetAtPath<Mesh>(path);
        bool create = mesh == null;
        if (create) mesh = new Mesh { name = "Mini_FloorTriangle" };
        mesh.Clear();
        mesh.vertices = new[] { new Vector3(cx - 1.5f * w, 0f, z0), new Vector3(cx, 0f, z0 + 2f * l), new Vector3(cx + 1.5f * w, 0f, z0) };
        mesh.triangles = new[] { 0, 1, 2 };   // clockwise seen from above = faces up
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        if (create) AssetDatabase.CreateAsset(mesh, path); else EditorUtility.SetDirty(mesh);
        return mesh;
    }

    static Material GetMaterial(string name, Color color)
    {
        string path = MaterialDir + "/" + name + ".mat";
        var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (mat != null) { mat.color = color; EditorUtility.SetDirty(mat); return mat; }
        Shader sh = Shader.Find("Universal Render Pipeline/Lit");
        if (sh == null) sh = Shader.Find("Standard");
        mat = new Material(sh) { color = color };
        AssetDatabase.CreateAsset(mat, path);
        return mat;
    }
}
