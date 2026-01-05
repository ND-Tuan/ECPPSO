using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public static class GenObstacle 
{
    public static Vector2[] GenConvexPolygon(int vertexCount, float maxSize)
    {
        // 🔹 Center phân bố đều toàn vùng
        Vector2 center = new Vector2(
            Random.Range(-Controller.Instance.areaL / 2f, Controller.Instance.areaL / 2f),
            Random.Range(-Controller.Instance.areaW / 2f, Controller.Instance.areaW / 2f)
        );

        float baseRadius = maxSize * Random.Range(0.7f, 0.9f);
        float angleStep = Mathf.PI * 2f / vertexCount;

        List<Vector2> points = new List<Vector2>();

        for (int i = 0; i < vertexCount; i++)
        {
            // 🔹 Góc gần đều → không self-intersect
            float angle = i * angleStep
                        + Random.Range(-angleStep * 0.2f, angleStep * 0.2f);

            // 🔹 Bán kính dao động nhẹ → không méo
            float r = baseRadius
                    + Random.Range(-maxSize * 0.15f, maxSize * 0.15f);

            Vector2 p = center + new Vector2(
                Mathf.Cos(angle) * r,
                Mathf.Sin(angle) * r
            );

            points.Add(p);
        }

        // 🔹 Cắt đa giác với vùng quan tâm
        List<Vector2> clippedPoints = ClipPolygonToArea(points);
        
        Debug.Log($"Before clip: {points.Count} vertices, After clip: {clippedPoints.Count} vertices");
        
        return clippedPoints.Count >= 3 ? clippedPoints.ToArray() : points.ToArray();
    }

    // Cắt đa giác với vùng quan tâm (hình chữ nhật)
    private static List<Vector2> ClipPolygonToArea(List<Vector2> polygon)
    {
        float halfL = Controller.Instance.areaL / 2f;
        float halfW = Controller.Instance.areaW / 2f;

        List<Vector2> output = new List<Vector2>(polygon);

        // Cắt với 4 cạnh của hình chữ nhật theo thứ tự ngược chiều kim đồng hồ
        // Mỗi cạnh được định nghĩa bởi điểm bắt đầu và hướng, pháp tuyến chỉ vào trong
        output = ClipAgainstEdge(output, new Vector2(-halfL, -halfW), new Vector2(0, 1)); // Left edge, normal points right
        output = ClipAgainstEdge(output, new Vector2(-halfL, halfW), new Vector2(1, 0));  // Top edge, normal points down
        output = ClipAgainstEdge(output, new Vector2(halfL, halfW), new Vector2(0, -1));  // Right edge, normal points left
        output = ClipAgainstEdge(output, new Vector2(halfL, -halfW), new Vector2(-1, 0)); // Bottom edge, normal points up

        return output;
    }

    // Cắt đa giác với một cạnh (phiên bản sửa với normal rõ ràng)
    private static List<Vector2> ClipAgainstEdge(List<Vector2> polygon, Vector2 edgePoint, Vector2 edgeNormal)
    {
        if (polygon.Count == 0) return polygon;

        List<Vector2> output = new List<Vector2>();

        for (int i = 0; i < polygon.Count; i++)
        {
            Vector2 current = polygon[i];
            Vector2 next = polygon[(i + 1) % polygon.Count];

            bool currentInside = Vector2.Dot(current - edgePoint, edgeNormal) >= 0;
            bool nextInside = Vector2.Dot(next - edgePoint, edgeNormal) >= 0;

            if (currentInside)
            {
                output.Add(current);
                if (!nextInside)
                {
                    // Cạnh đi từ trong ra ngoài → thêm giao điểm
                    Vector2 intersection = LineIntersection(current, next, edgePoint, edgeNormal);
                    output.Add(intersection);
                }
            }
            else if (nextInside)
            {
                // Cạnh đi từ ngoài vào trong → thêm giao điểm
                Vector2 intersection = LineIntersection(current, next, edgePoint, edgeNormal);
                output.Add(intersection);
            }
        }

        return output;
    }

    // Tìm giao điểm của đoạn thẳng (p1->p2) với đường thẳng có điểm và pháp tuyến cho trước
    private static Vector2 LineIntersection(Vector2 p1, Vector2 p2, Vector2 linePoint, Vector2 lineNormal)
    {
        Vector2 segmentDir = p2 - p1;
        float denominator = Vector2.Dot(segmentDir, lineNormal);
        
        if (Mathf.Abs(denominator) < 0.0001f)
        {
            // Đoạn thẳng song song với cạnh, trả về điểm giữa
            return (p1 + p2) * 0.5f;
        }

        float t = Vector2.Dot(linePoint - p1, lineNormal) / denominator;
        return p1 + segmentDir * t;
    }
}
