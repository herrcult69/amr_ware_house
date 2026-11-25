using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// XStack Mini dorm-room arena (plan MINI_SIM_PLAN.md 6.1 / 6.2). Builds the Mini_* part prefabs and the
// Mini_Dorm scene from the constants below. Re-runnable: after measuring the room, edit the arena table,
// re-run, re-export locations. Overwrites only its own Mini_* prefabs, Mini_Dorm.unity and Mini_*.mat.
//   Unity -batchmode -nographics -quit -executeMethod MiniDormBuilder.Build -logFile <log>
//
// Coordinates. Arena frame: near-left floor corner = (0, 0), ax along ARENA_W (to the right when looking from the
// near end), ay along ARENA_L (toward the far end). Unity: X = ax, Z = ay, Y up, arena corner at the Unity origin.
// The robot starts at START facing +ay (Unity +Z). ROS map/odom frame = robot spawn (PlanarOdometryPublisher and
// RosLocationExport both use the spawn pose; gmapping starts there too):
//   map_x = ay - START_Y      (robot forward)
//   map_y = START_X - ax      (robot left)
public static class MiniDormBuilder
{
    // ---- 6.1 Arena table (metres). Measure the room, change these, re-run. ----
    public const float ARENA_W = 1.8f;      // narrowest floor width minus ~0.2 m
    public const float ARENA_L = 3.0f;      // free floor length minus ~0.3 m
    public const float DOCK_AISLE = 0.75f;  // >= clear floor in front of each rack (checked below)
    public const float PASS_W = 0.60f;      // >= any gap the robot drives through (checked below)
    public const float WALL_H = 0.20f;      // foam-board panels, above the 77.5 mm scan plane
    public const float WALL_T = 0.005f;     // foam-board thickness, outside the arena
    public const float PANEL_L = 0.60f;     // one panel; walls are tiled with these

    // Layout (arena frame).
    public const float RACK_A_X0 = 0.15f;              // left end of Rack A (3 bays, against the far wall, faces -ay)
    public const float RACK_B_Y0 = 1.75f;              // near end of Rack B (2 bays, against the right wall, faces -ax)
    public const bool RACK_B_ENABLED = true;           // drop Rack B if the real floor is narrower than ~1.6 m
    public const float STATION_Y = 0.50f;              // station centre ay, against the left wall, faces +ax
    public const float STATIC_BOX_X = 0.45f, STATIC_BOX_Y = 1.65f, STATIC_BOX_SIZE = 0.20f;
    public const float OBSTACLE_Y = 1.20f;             // dynamic obstacle crossing line (ay)
    public const float OBSTACLE_X0 = 0.15f, OBSTACLE_X1 = 1.65f, OBSTACLE_SPEED = 0.30f, OBSTACLE_PAUSE = 1.0f;
    public const float START_X = ARENA_W / 2f, START_Y = 0.35f; // drive_center spawn, facing +ay

    // ---- 6.2 Parts (metres). ----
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

    // Loaded bays: {bay, tier}. Tier 1 or 2.
    static readonly int[,] RackALoads = { { 0, 1 }, { 0, 2 }, { 1, 1 }, { 2, 2 } };
    static readonly int[,] RackBLoads = { { 0, 1 }, { 1, 2 } };

    const string PrefabDir = "Assets/Prefabs";
    const string ScenePath = "Assets/Scenes/Mini_Dorm.unity";
    const string MaterialDir = "Assets/Materials";

    static Material matWall, matRack, matPallet, matLoad, matStation, matObstacle, matFloor;

    [MenuItem("Tools/AMR/Build Mini Dorm (prefabs + scene)")]
    public static void Build()
    {
        CheckLayout();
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
        var cam = Object.FindObjectOfType<Camera>();
        cam.transform.position = new Vector3(ARENA_W / 2f, 3.2f, ARENA_L / 2f - 0.6f);
        cam.transform.rotation = Quaternion.Euler(75f, 0f, 0f);
        cam.nearClipPlane = 0.02f;

        var floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
        floor.name = "Floor";
        floor.transform.position = new Vector3(ARENA_W / 2f, -0.01f, ARENA_L / 2f);
        floor.transform.localScale = new Vector3(ARENA_W + 1f, 0.02f, ARENA_L + 1f);
        floor.GetComponent<Renderer>().sharedMaterial = matFloor;
        floor.isStatic = true;
        // Collider: one flat triangle covering the whole floor, top at y 0, instead of the cube's box. Against the
        // 2.8 m x 4 m box the drive wheels (small convex hulls) slipped by a position-dependent amount in in-place spins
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
        var rackA = Place(rack3, racks, "Mini_Rack3_A",
            new Vector3(RACK_A_X0 + RackLength(3) / 2f, 0, ARENA_L - RACK_DEPTH / 2f), 180f);
        LoadRack(pallet, pallets, rackA.transform, "A", 3, RackALoads);
        if (RACK_B_ENABLED)
        {
            var rackB = Place(rack2, racks, "Mini_Rack2_B",
                new Vector3(ARENA_W - RACK_DEPTH / 2f, 0, RACK_B_Y0 + RackLength(2) / 2f), 270f);
            LoadRack(pallet, pallets, rackB.transform, "B", 2, RackBLoads);
        }

        // Station: root pivot on the top face (export height = deposit height), local +Z = front face.
        Place(station, null, "Mini_Station", new Vector3(STATION_D / 2f, STATION_H, STATION_Y), 90f);

        var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = "Static_Box";
        box.transform.position = new Vector3(STATIC_BOX_X, STATIC_BOX_SIZE / 2f, STATIC_BOX_Y);
        box.transform.localScale = Vector3.one * STATIC_BOX_SIZE;
        box.GetComponent<Renderer>().sharedMaterial = matWall;
        box.isStatic = true;

        var walker = Place(obstacle, null, "Mini_Obstacle", new Vector3(OBSTACLE_X0, 0, OBSTACLE_Y), 0f).GetComponent<HumanWalker>();
        walker.pathEnd = new Vector3(OBSTACLE_X1 - OBSTACLE_X0, 0, 0);
        walker.speed = OBSTACLE_SPEED;
        walker.pauseTime = OBSTACLE_PAUSE;
        PrefabUtility.RecordPrefabInstancePropertyModifications(walker);

        // Robot: the xstack_mini root origin coincides with drive_centre (wheel axle on the floor).
        var robotInstance = Place(robot, null, "xstack_mini", new Vector3(START_X, 0, START_Y), 0f);

        // Player options + ground truth (Mini_Dorm only). Its spawn = the saved drive_centre pose = ROS map origin.
        var spawn = robotInstance.GetComponentsInChildren<Transform>(true).Single(t => t.name == "drive_centre");
        var simArgs = new GameObject("MiniSimArgs").AddComponent<MiniSimArgs>();
        simArgs.gameObject.AddComponent<MiniGroundTruthMonitor>();   // /ground_truth/pallets + /ground_truth/fork_contacts
        simArgs.spawnPosition = spawn.position;
        simArgs.spawnYaw = spawn.eulerAngles.y;

        EditorSceneManager.SaveScene(scene, ScenePath);
        AssetDatabase.SaveAssets();
        Debug.Log("[MiniDormBuilder] Saved " + ScenePath + " (" + ARENA_W + " x " + ARENA_L + " m)");
    }

    // Fails the build if a measured room no longer fits the aisle / passage rules of plan 6.1.
    static void CheckLayout()
    {
        void Need(bool ok, string what) { if (!ok) throw new System.InvalidOperationException("Mini_Dorm layout: " + what); }
        Need(RACK_A_X0 + RackLength(3) <= ARENA_W - (RACK_B_ENABLED ? RACK_DEPTH : 0f), "Rack A runs into Rack B / the right wall");
        Need(ARENA_L - RACK_DEPTH - (STATIC_BOX_Y + STATIC_BOX_SIZE / 2f) >= DOCK_AISLE, "Rack A dock aisle blocked by the static box");
        if (RACK_B_ENABLED)
        {
            Need(RACK_B_Y0 + RackLength(2) <= ARENA_L - RACK_DEPTH, "Rack B overlaps Rack A");
            Need(ARENA_W - RACK_DEPTH - (STATIC_BOX_X + STATIC_BOX_SIZE / 2f) >= DOCK_AISLE, "Rack B dock aisle blocked by the static box");
        }
        Need(ARENA_W - STATION_D >= DOCK_AISLE, "no dock aisle in front of the station");
        Need(STATIC_BOX_X - STATIC_BOX_SIZE / 2f >= PASS_W || ARENA_W - (STATIC_BOX_X + STATIC_BOX_SIZE / 2f) >= PASS_W, "no passage past the static box");
        Need(PANEL_L > 0 && WALL_H > 0.0775f + 0.05f, "walls must stand above the scan plane");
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
        walker.pathEnd = new Vector3(OBSTACLE_X1 - OBSTACLE_X0, 0, 0);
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
