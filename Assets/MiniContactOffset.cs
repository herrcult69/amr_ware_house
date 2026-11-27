using UnityEngine;

// Mini_Arena only: sets Collider.contactOffset (not serialized by Unity) on every child collider at Awake.
// The default 10 mm offset is larger than the mini parts (3 mm shelf, 10 mm forks/deck, 5 mm fork clearance). It
// made PhysX generate speculative contacts between the forks and an idle pallet that woke it and pulled it ~7 mm
// toward the robot before any real touch (Mini_Pallet_A3_T2, brief #5). 2 mm stays above one fixed step of the
// fastest mini motion (0.30 m/s walker x 0.01 s = 3 mm summed with the other shape's offset).
public class MiniContactOffset : MonoBehaviour
{
    [Min(0.0005f)] public float contactOffset = 0.002f;

    void Awake()
    {
        foreach (var c in GetComponentsInChildren<Collider>(true)) c.contactOffset = contactOffset;
    }
}
