// Câmera que acompanha o Go2 no modo Mirror, com um deslocamento fixo no mundo (sem girar junto
// com o robô, para dar para ver a mudança de rumo enquanto ele anda em círculo).

using UnityEngine;

public class MirrorCameraFollow : MonoBehaviour
{
    public Transform target;
    public Vector3 offset = new Vector3(1.0f, 0.7f, -1.2f);
    [Tooltip("Suavização (1/s). 0 = segue sem atraso.")]
    public float smoothing = 4f;

    void LateUpdate()
    {
        if (target == null) return;
        Vector3 goal = target.position + offset;
        transform.position = smoothing > 0f
            ? Vector3.Lerp(transform.position, goal, 1f - Mathf.Exp(-smoothing * Time.deltaTime))
            : goal;
        transform.LookAt(target.position);
    }
}
