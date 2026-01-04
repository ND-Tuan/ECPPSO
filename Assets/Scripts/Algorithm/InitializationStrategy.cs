using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Các chiến lược khởi tạo vị trí cho PSO/ECPPSO
/// </summary>
public static class InitializationStrategy
{
    /// <summary>
    /// Khởi tạo đều trên toàn vùng (Uniform Random)
    /// Coverage ban đầu cao nhất nhưng khó cải thiện
    /// </summary>
    public static void InitializeUniform(Particle p, int stationNum, int areaL, int areaW)
    {
        for (int j = 0; j < stationNum; j++)
        {
            Vector2 pos = GenerateValidPosition(areaL, areaW);
            p.pos.Add(pos);
        }
    }

    /// <summary>
    /// Khởi tạo theo cụm (Clustered)
    /// Tạo các tâm cụm và phân bố stations xung quanh
    /// Coverage thấp hơn Uniform, cho PSO nhiều không gian cải thiện
    /// </summary>
    public static void InitializeClustered(Particle p, int stationNum, int areaL, int areaW, float radius)
    {
        int clusterCount = Controller.Instance.clusterCount;
        List<Vector2> clusterCenters = new List<Vector2>();
        
        // Tạo các tâm cụm ngẫu nhiên
        for (int c = 0; c < clusterCount; c++)
        {
            Vector2 center = GenerateValidPosition(areaL, areaW);
            clusterCenters.Add(center);
        }
        
        // Phân bố stations vào các cụm
        int stationsPerCluster = stationNum / clusterCount;
        int remainder = stationNum % clusterCount;
        
        for (int c = 0; c < clusterCount; c++)
        {
            int stationsInThisCluster = stationsPerCluster + (c < remainder ? 1 : 0);
            Vector2 clusterCenter = clusterCenters[c];
            
            for (int j = 0; j < stationsInThisCluster; j++)
            {
                Vector2 pos = GeneratePositionInCluster(clusterCenter, radius, areaL, areaW);
                p.pos.Add(pos);
            }
        }
    }

    /// <summary>
    /// Khởi tạo theo phân phối Gauss (Normal Distribution)
    /// Tập trung quanh tâm vùng với mật độ giảm dần ra ngoài
    /// Coverage trung bình, cấu trúc tốt cho tối ưu hóa
    /// </summary>
    public static void InitializeGaussian(Particle p, int stationNum, int areaL, int areaW)
    {
        float spread = Controller.Instance.gaussianSpread;
        float sigmaX = areaL * spread / 2f;
        float sigmaY = areaW * spread / 2f;
        
        for (int j = 0; j < stationNum; j++)
        {
            Vector2 pos = GenerateGaussianPosition(sigmaX, sigmaY, areaL, areaW);
            p.pos.Add(pos);
        }
    }

    /// <summary>
    /// Khởi tạo theo lưới (Grid Based)
    /// Phân bố đều theo lưới với nhiễu nhỏ
    /// Coverage cao và đồng đều
    /// </summary>
    public static void InitializeGrid(Particle p, int stationNum, int areaL, int areaW)
    {
        // Tính số cột và hàng tối ưu
        int cols = Mathf.CeilToInt(Mathf.Sqrt(stationNum * areaL / (float)areaW));
        int rows = Mathf.CeilToInt(stationNum / (float)cols);
        
        float cellWidth = areaL / (float)cols;
        float cellHeight = areaW / (float)rows;
        
        float noiseAmount = Controller.Instance.gridNoise;
        
        int stationIndex = 0;
        for (int row = 0; row < rows && stationIndex < stationNum; row++)
        {
            for (int col = 0; col < cols && stationIndex < stationNum; col++)
            {
                // Tính vị trí trung tâm ô lưới
                float x = -areaL / 2f + (col + 0.5f) * cellWidth;
                float y = -areaW / 2f + (row + 0.5f) * cellHeight;
                
                // Thêm nhiễu ngẫu nhiên
                x += Random.Range(-cellWidth * noiseAmount, cellWidth * noiseAmount);
                y += Random.Range(-cellHeight * noiseAmount, cellHeight * noiseAmount);
                
                Vector2 pos = new Vector2(x, y);
                
                // Clamp trong vùng
                pos.x = Mathf.Clamp(pos.x, -areaL / 2f, areaL / 2f);
                pos.y = Mathf.Clamp(pos.y, -areaW / 2f, areaW / 2f);
                
                // Kiểm tra vật cản
                if (Controller.Instance.useObstacles && IsInsideObstacle(pos))
                {
                    pos = GenerateValidPosition(areaL, areaW);
                }
                
                p.pos.Add(pos);
                stationIndex++;
            }
        }
    }

    // =====================================================
    // Helper Methods
    // =====================================================

    /// <summary>
    /// Tạo vị trí hợp lệ không nằm trong vật cản
    /// </summary>
    private static Vector2 GenerateValidPosition(int areaL, int areaW)
    {
        Vector2 pos = new Vector2(
            Random.Range(-areaL / 2f, areaL / 2f),
            Random.Range(-areaW / 2f, areaW / 2f)
        );
        
        if (!Controller.Instance.useObstacles || Controller.Instance.Obstacles.Count == 0)
            return pos;
        
        int attempts = 0;
        int maxAttempts = 100;
        
        while (IsInsideObstacle(pos) && attempts < maxAttempts)
        {
            pos = new Vector2(
                Random.Range(-areaL / 2f, areaL / 2f),
                Random.Range(-areaW / 2f, areaW / 2f)
            );
            attempts++;
        }
        
        return pos;
    }

    /// <summary>
    /// Tạo vị trí trong một cụm
    /// </summary>
    private static Vector2 GeneratePositionInCluster(Vector2 center, float radius, int areaL, int areaW)
    {
        int attempts = 0;
        int maxAttempts = 50;
        Vector2 pos;
        
        do
        {
            float angle = Random.Range(0f, 360f) * Mathf.Deg2Rad;
            float distance = Random.Range(0f, radius * 2f);
            
            Vector2 offset = new Vector2(Mathf.Cos(angle), Mathf.Sin(angle)) * distance;
            pos = center + offset;
            
            // Clamp trong vùng
            pos.x = Mathf.Clamp(pos.x, -areaL / 2f, areaL / 2f);
            pos.y = Mathf.Clamp(pos.y, -areaW / 2f, areaW / 2f);
            
            attempts++;
            
            if (!Controller.Instance.useObstacles || !IsInsideObstacle(pos))
                break;
                
        } while (attempts < maxAttempts);
        
        // Fallback nếu không tìm được vị trí hợp lệ
        if (Controller.Instance.useObstacles && IsInsideObstacle(pos))
        {
            pos = GenerateValidPosition(areaL, areaW);
        }
        
        return pos;
    }

    /// <summary>
    /// Tạo vị trí theo phân phối Gauss (Box-Muller transform)
    /// </summary>
    private static Vector2 GenerateGaussianPosition(float sigmaX, float sigmaY, int areaL, int areaW)
    {
        int attempts = 0;
        int maxAttempts = 100;
        Vector2 pos;
        
        do
        {
            // Box-Muller transform để tạo phân phối chuẩn
            float u1 = Random.Range(0.0001f, 1f);
            float u2 = Random.Range(0f, 1f);
            float z0 = Mathf.Sqrt(-2f * Mathf.Log(u1)) * Mathf.Cos(2f * Mathf.PI * u2);
            float z1 = Mathf.Sqrt(-2f * Mathf.Log(u1)) * Mathf.Sin(2f * Mathf.PI * u2);
            
            pos = new Vector2(z0 * sigmaX, z1 * sigmaY);
            
            // Clamp trong vùng
            pos.x = Mathf.Clamp(pos.x, -areaL / 2f, areaL / 2f);
            pos.y = Mathf.Clamp(pos.y, -areaW / 2f, areaW / 2f);
            
            attempts++;
            
            if (!Controller.Instance.useObstacles || !IsInsideObstacle(pos))
                break;
                
        } while (attempts < maxAttempts);
        
        // Fallback nếu không tìm được vị trí hợp lệ
        if (Controller.Instance.useObstacles && IsInsideObstacle(pos))
        {
            pos = GenerateValidPosition(areaL, areaW);
        }
        
        return pos;
    }

    /// <summary>
    /// Kiểm tra vị trí có nằm trong vật cản không
    /// </summary>
    private static bool IsInsideObstacle(Vector2 pos)
    {
        foreach (var obstacle in Controller.Instance.Obstacles)
        {
            if (obstacle != null && obstacle.Contains(pos))
                return true;
        }
        return false;
    }
}
