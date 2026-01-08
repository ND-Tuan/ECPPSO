using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class CoverageVisualizer : MonoBehaviour
{
    [Header("Visualization Settings")]
    public bool showCoverage = true;
    public bool showObstacleBlocks = true;
    
    [Header("Colors")]
    public Color coveredColor = new Color(0f, 1f, 0f, 0.3f);      // Xanh lá nhạt - đã bao phủ
    public Color uncoveredColor = new Color(1f, 0f, 0f, 0.3f);    // Đỏ nhạt - chưa bao phủ
    public Color obstacleBlockColor = new Color(0.3f, 0.3f, 0.3f, 0.5f); // Xám - bị vật cản chặn
    
    [Header("Grid Settings")]
    public float cellSize = 1f;
    public bool showGrid = true;
    public Color gridColor = new Color(0.5f, 0.5f, 0.5f, 0.2f);
    
    [Header("Rendering")]
    public string sortingLayerName = "Default";
    public int sortingOrder = 0;
    
    private GameObject coverageParent;
    private List<GameObject> coverageCells = new List<GameObject>();
    private Controller controller;
    
    private void Awake()
    {
        controller = Controller.Instance;
        if (controller == null)
        {
            controller = FindObjectOfType<Controller>();
        }
    }
    
    private void Start()
    {
        CreateCoverageGrid();
    }
    
    // Tạo grid visualization
    private void CreateCoverageGrid()
    {
        // Clear existing
        if (coverageParent != null)
        {
            Destroy(coverageParent);
        }
        coverageCells.Clear();
        
        coverageParent = new GameObject("Coverage Visualization");
        
        int areaL = controller.areaL;
        int areaW = controller.areaW;
        float offsetX = -areaL / 2f;
        float offsetY = -areaW / 2f;
        
        // Tạo các ô grid
        for (int y = 0; y < areaW; y++)
        {
            for (int x = 0; x < areaL; x++)
            {
                GameObject cell = GameObject.CreatePrimitive(PrimitiveType.Quad);
                cell.name = $"Cell_{x}_{y}";
                cell.transform.parent = coverageParent.transform;
                cell.transform.position = new Vector3(offsetX + x + 0.5f, offsetY + y + 0.5f, 1f); // z=1 để ở sau stations
                cell.transform.localScale = new Vector3(cellSize, cellSize, 1f);
                
                // Tạo material mới cho mỗi cell
                Renderer renderer = cell.GetComponent<Renderer>();
                renderer.material = new Material(Shader.Find("Sprites/Default"));
                renderer.material.color = uncoveredColor;
                
                // Set sorting layer
                renderer.sortingLayerName = sortingLayerName;
                renderer.sortingOrder = sortingOrder;
                
                // Disable collider
                Collider collider = cell.GetComponent<Collider>();
                if (collider != null) Destroy(collider);
                
                coverageCells.Add(cell);
            }
        }
        
        Debug.Log($"✅ Đã tạo {coverageCells.Count} cells cho coverage visualization");
    }
    
    // Cập nhật hiển thị coverage dựa trên particle hiện tại
    public void UpdateCoverage(Particle particle)
    {
        if (!showCoverage || particle == null)
        {
            HideCoverage();
            return;
        }
        
        ShowCoverage();
        
        int areaL = controller.areaL;
        int areaW = controller.areaW;
        float offsetX = -areaL / 2f;
        float offsetY = -areaW / 2f;
        float stationRadius = controller.stationRadius;
        
        // Reset tất cả về uncovered
        foreach (var cell in coverageCells)
        {
            if (cell != null)
            {
                cell.GetComponent<Renderer>().material.color = uncoveredColor;
            }
        }
        
        // Đánh dấu các điểm bị obstacle block (nếu có)
        if (showObstacleBlocks && controller.useObstacles)
        {
            for (int y = 0; y < areaW; y++)
            {
                for (int x = 0; x < areaL; x++)
                {
                    int idx = y * areaL + x;
                    if (controller.obstacleBlockedPoints != null && 
                        controller.obstacleBlockedPoints[idx])
                    {
                        coverageCells[idx].GetComponent<Renderer>().material.color = obstacleBlockColor;
                    }
                }
            }
        }
        
        // Đánh dấu các điểm được bao phủ bởi stations
        System.Collections.BitArray coveredBits = new System.Collections.BitArray(areaL * areaW);
        
        for (int sIdx = 0; sIdx < particle.pos.Count; sIdx++)
        {
            Vector2 stationPos = particle.pos[sIdx];
            // Lấy bán kính riêng của station này
            float radius = controller.stationRadii != null && controller.stationRadii.Count > sIdx 
                ? controller.stationRadii[sIdx] 
                : controller.stationRadius;
            
            int xMin = Mathf.Max(0, Mathf.FloorToInt(stationPos.x - radius - offsetX));
            int xMax = Mathf.Min(areaL - 1, Mathf.CeilToInt(stationPos.x + radius - offsetX));
            int yMin = Mathf.Max(0, Mathf.FloorToInt(stationPos.y - radius - offsetY));
            int yMax = Mathf.Min(areaW - 1, Mathf.CeilToInt(stationPos.y + radius - offsetY));
            
            for (int y = yMin; y <= yMax; y++)
            {
                for (int x = xMin; x <= xMax; x++)
                {
                    int idx = y * areaL + x;
                    if (coveredBits[idx]) continue;
                    
                    // Bỏ qua điểm nằm trong vật cản
                    if (controller.useObstacles && 
                        controller.obstacleBlockedPoints != null && 
                        controller.obstacleBlockedPoints[idx])
                        continue;
                    
                    Vector2 sample = new Vector2(offsetX + x + 0.5f, offsetY + y + 0.5f);
                    float sqrDist = (stationPos - sample).sqrMagnitude;
                    
                    if (sqrDist <= radius * radius)
                    {
                        // Kiểm tra raycast nếu cần
                        if (controller.useObstacles && IsBlockedByObstacle(stationPos, sample))
                        {
                            continue;
                        }
                        
                        coveredBits[idx] = true;
                        coverageCells[idx].GetComponent<Renderer>().material.color = coveredColor;
                    }
                }
            }
        }
    }
    
    // Cập nhật coverage dựa trên list positions
    public void UpdateCoverage(List<Vector2> positions)
    {
        if (!showCoverage || positions == null || positions.Count == 0)
        {
            HideCoverage();
            return;
        }
        
        // Tạo particle tạm để sử dụng hàm UpdateCoverage
        Particle tempParticle = new Particle(positions.Count);
        tempParticle.pos = new List<Vector2>(positions);
        
        UpdateCoverage(tempParticle);
    }
    
    // Kiểm tra xem có vật cản chắn giữa 2 điểm không
    private bool IsBlockedByObstacle(Vector2 from, Vector2 to)
    {
        Vector2 direction = to - from;
        float distance = direction.magnitude;
        
        if (distance < 0.01f) return false;
        
        RaycastHit2D hit = Physics2D.Raycast(from, direction.normalized, distance, LayerMask.GetMask("Obstacle"));
        
        return hit.collider != null;
    }
    
    // Hiển thị coverage visualization
    public void ShowCoverage()
    {
        if (coverageParent != null)
        {
            coverageParent.SetActive(true);
        }
    }
    
    // Ẩn coverage visualization
    public void HideCoverage()
    {
        if (coverageParent != null)
        {
            coverageParent.SetActive(false);
        }
    }
    
    // Toggle hiển thị
    public void ToggleCoverage()
    {
        showCoverage = !showCoverage;
        
        if (showCoverage)
            ShowCoverage();
        else
            HideCoverage();
    }
    
    // Vẽ grid lines (gọi từ OnDrawGizmos hoặc trong Update với LineRenderer)
    private void OnDrawGizmos()
    {
        if (!showGrid || controller == null) return;
        
        int areaL = controller.areaL;
        int areaW = controller.areaW;
        float offsetX = -areaL / 2f;
        float offsetY = -areaW / 2f;
        
        Gizmos.color = gridColor;
        
        // Vẽ các đường ngang
        for (int y = 0; y <= areaW; y++)
        {
            Vector3 start = new Vector3(offsetX, offsetY + y, 0);
            Vector3 end = new Vector3(offsetX + areaL, offsetY + y, 0);
            Gizmos.DrawLine(start, end);
        }
        
        // Vẽ các đường dọc
        for (int x = 0; x <= areaL; x++)
        {
            Vector3 start = new Vector3(offsetX + x, offsetY, 0);
            Vector3 end = new Vector3(offsetX + x, offsetY + areaW, 0);
            Gizmos.DrawLine(start, end);
        }
    }
    
    // Xóa visualization
    public void Clear()
    {
        if (coverageParent != null)
        {
            Destroy(coverageParent);
        }
        coverageCells.Clear();
    }
    
    // Cập nhật khi area size thay đổi
    public void RefreshGrid()
    {
        Clear();
        CreateCoverageGrid();
    }
}
