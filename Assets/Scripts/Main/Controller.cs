using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using Unity.VisualScripting;
using UnityEngine;


public class Controller : MonoBehaviour
{
    public enum OptimizerType { PSO, ECPPSO, GA}
    public enum TestType { RandomInit, LoadInit }
    public enum InitMode { Uniform, Clustered, Gaussian, Grid }

    [Header("General Settings")]
    public bool useObstacles = false;

    public OptimizerType optimizerType;
    public TestType testType;
    public InitMode initMode = InitMode.Clustered;
    
    [Header("Initialization Settings")]
    public int clusterCount = 5; // Số cụm cho Clustered mode
    [Range(0.1f, 1.0f)] public float gaussianSpread = 0.3f; // Độ phân tán cho Gaussian (0.1=tập trung, 1.0=rải rộng)
    [Range(0f, 0.5f)] public float gridNoise = 0.2f; // Độ nhiễu cho Grid mode (0=lưới hoàn hảo, 0.5=nhiễu mạnh)
    
    public bool useGA = true;
    public bool useSE = true;
    public bool useNEP = true;

    public bool AutoSaveInitial = true;
    public string filePath;
    public bool SaveResults = true;
    public string fitnessFilePath;
    public bool SaveRunTimes = true;
    public string RunTimeFilePath;
    public string totalRunTimeFilePath;

    [SerializeField] private GameObject stationPrefab;
    private List<Station> Stations_List = new List<Station>();
    private List<float> FitnessValuesList = new List<float>();
    private List<Vector2> LineGraphPoints = new List<Vector2>();
    private List<List<Vector2>> SolutionsList = new List<List<Vector2>>();
    private IOptimizer optimizer;
    
    [Header("Visualization")]
    public CoverageVisualizer coverageVisualizer;

    public float bounceOffset = 1.0f;
    private bool isOptimizing = false;
    private float bestCoverage = 0f;
    private int bestIter = 0;

    [Header("Area & Grid")]
    public int areaL = 50;
    public int areaW = 50;

    [Header("Base station & sampling")]
    public int station_num = 50; // number of stations to deploy (per solution)
    public float stationRadius = 5f;

    [Header("PSO params")]
    public int populationSize = 50;
    public int maxIterations = 200;
    public float w = 0.4f;
    public float c1 = 2.0f;
    public float c2 = 2.0f;

    [Header("ECPPSO params")]
    [Range(0, 100)] public int G_percent = 15; // bottom G% to apply SE
    public int neighborCount = 3;

    [Header("GA params")]
    [Range(0, 100)] public int E_percent = 15;      //% cá thể ưu tú làm cha mẹ
    [Range(0, 1)] public float mutationRate = 0.05f;  // xác suất đột biến
    [Range(0, 10)] public float mutationStep = 1.0f;   // độ dịch chuyển đột biến

    [Header("Obstacle")]
    public GameObject obstaclePolygonPrefab;
    public List<PolygonMesh> Obstacles = new List<PolygonMesh>();
    public BitArray obstacleBlockedPoints; // Lưu trữ điểm nào nằm trong vật cản (public để CoverageVisualizer truy cập)
    
    public int obstacleCount = 8;   // số vật cản
    public Vector2 radiusRange = new Vector2(2f, 6f);  // phạm vi bán kính vật cản
    public Vector2 vertexCountRange = new Vector2(4, 10); // phạm vi số đỉnh vật cản
   
    [Header("Avoidance Settings")]
    public float avoidanceStrength = 0.4f;     // γ: cường độ lực né
    public float avoidanceRange = 2.0f;        // vùng ảnh hưởng: 2 × radius
    public float delta = 0.1f;         // 𝛿 hệ số đẩy ngược 
    public float epsilon = 0.05f;        //  𝜀 Hệ số giảm SE



    //List
    private List<float> PSO_FitnessValues = new List<float>();
    private List<float> ECPPSO_FitnessValues = new List<float>();
    private List<float> ECPPSO_GA_FitnessValues = new List<float>();


    // Timing
    private List<float> PSO_RunTimes = new List<float>();
    private List<float> ECPPSO_RunTimes = new List<float>();
    private List<float> ECPPSO_GA_RunTimes = new List<float>();

    // Total run time
    private List<float> PSO_TotalRunTime = new List<float>();
    private List<float> ECPPSO_TotalRunTime = new List<float>();
    private List<float> ECPPSO_GA_TotalRunTime = new List<float>();


    private float timeOptimization = 0f;
    // runtime tracking
    private List<float> runTimes = new List<float>();

    public DataStruc dataStruc = new DataStruc();

    // Singleton instance
    public static Controller Instance;

    private void Awake()
    {
        if (Instance == null)
            Instance = this;
        else
            Destroy(gameObject);

        if (testType == TestType.LoadInit)
            LoadInitial();
    }

    // Start is called before the first frame update
    void Start()
    {
        UI.Instance.GenMap(areaL, areaW);
        UI.Instance.GenGraph(maxIterations);

        if (useObstacles)  GenObstacles();

        GenStations();
        

        // switch (optimizerType)
        // {
        //     case OptimizerType.PSO:
        //         optimizer = new PSO();
        //         break;
        //     case OptimizerType.ECPPSO:
        //         optimizer = new ECPPSO();
        //         break;
        //     case OptimizerType.GA:
        //         optimizer = new GA_alone();
        //         break;
        // }

        // optimizer.Initialize();

        // StartCoroutine(RunOptimization()); 

        StartCoroutine(SetUp());

    }


    private IEnumerator RunOptimization()
    {
        isOptimizing = true;
        var best = optimizer.GetBestSolution();

        // start timer for this optimization run
        float runStart = Time.realtimeSinceStartup;

        for (int i = 0; i < maxIterations; i++)
        {
            float iterStart = Time.realtimeSinceStartup;

            optimizer.RunIteration();
            best = optimizer.GetBestSolution();

            SolutionsList.Add(best);

            yield return new WaitUntil(() => Stations_List[station_num - 1].isMoving == false);

            float coverage = optimizer.GetBestCoverage();

            if (coverage > bestCoverage)
            {
                bestCoverage = coverage;
                bestIter = i + 1;
            }

            float x = (i + 1) / (float)maxIterations;

            FitnessValuesList.Add(coverage);
            LineGraphPoints.Add(new Vector2(70 * x, 50 * (coverage / 100f)));

            UI.Instance.DrawPath(i, LineGraphPoints[i]);
            UI.Instance.UpdateInfoLine(i + 1, FitnessValuesList[i], LineGraphPoints[i]);
            
            // Cập nhật coverage visualization mỗi iteration
            if (coverageVisualizer != null)
            {
                coverageVisualizer.UpdateCoverage(best);
            }

            float iterElapsed = (Time.realtimeSinceStartup - iterStart)*1000;

            runTimes.Add(iterElapsed);

            Debug.Log($"Iteration {i + 1}: Fitness = {coverage}%, IterTime = {iterElapsed:F2}ms");

            yield return null;
        }

        isOptimizing = false;

        if (SaveResults) SaveFitnessValues(FitnessValuesList);

        // record total runtime for this optimizer run
        timeOptimization = Time.realtimeSinceStartup - runStart;

        Debug.Log($"Best Coverage = {bestCoverage:F4}% in iteration {bestIter}. Total runtime = {timeOptimization:F4}s");

    }

    private void GenStations()
    {
        // Clear existing stations
        foreach (var station in Stations_List)
        {
            Destroy(station.gameObject);
        }
        Stations_List.Clear();


        for (int i = 0; i < station_num; i++)
        {
            Vector2 pos = Vector2.zero;
            GameObject stationObj = Instantiate(stationPrefab);
            Station station = stationObj.GetComponent<Station>();
            station.Initialize(pos, stationRadius);
            Stations_List.Add(station);
        }
    }

    public void GenObstacles()
    {
        foreach (var o in Obstacles)
        {
            if (o != null) Destroy(o.gameObject);
        }
        Obstacles.Clear();

        // Load obstacles từ dataStruc nếu testType là LoadInit
        if (testType == TestType.LoadInit && dataStruc.obstacles != null && dataStruc.obstacles.Count > 0)
        {
            foreach (var obsData in dataStruc.obstacles)
            {
                GameObject obsObj = Instantiate(obstaclePolygonPrefab);
                PolygonMesh polygonMesh = obsObj.GetComponent<PolygonMesh>();
                polygonMesh.CreatePolygon(obsData.vertices);
                Obstacles.Add(polygonMesh);
            }
            Debug.Log($"✅ Đã load {Obstacles.Count} obstacles từ file");
            PrecomputeObstaclePoints();
            return;
        }

        // Generate random obstacles
        for (int i = 0; i < obstacleCount; i++)
        {
            float radius = UnityEngine.Random.Range(radiusRange.x, radiusRange.y);
            int vertexCount = UnityEngine.Random.Range((int)vertexCountRange.x, (int)vertexCountRange.y + 1);

            Vector2[] points = GenObstacle.GenConvexPolygon(vertexCount, radius);

            GameObject obsObj = Instantiate(obstaclePolygonPrefab);
            PolygonMesh polygonMesh = obsObj.GetComponent<PolygonMesh>();
            polygonMesh.CreatePolygon(points);

            // Store obstacle
            Obstacles.Add(polygonMesh);
        }
        
        // Tính trước các điểm nằm trong vật cản
        PrecomputeObstaclePoints();
    }
    
    // Tính trước các điểm grid nào nằm trong vật cản
    private void PrecomputeObstaclePoints()
    {
        int total = areaL * areaW;
        obstacleBlockedPoints = new BitArray(total);
        
        if (!useObstacles || Obstacles.Count == 0)
            return;
            
        float offsetX = -areaL / 2f;
        float offsetY = -areaW / 2f;
        
        for (int y = 0; y < areaW; y++)
        {
            for (int x = 0; x < areaL; x++)
            {
                int idx = y * areaL + x;
                Vector2 point = new Vector2(offsetX + x + 0.5f, offsetY + y + 0.5f);
                
                // Kiểm tra xem điểm có nằm trong vật cản nào không
                foreach (var obs in Obstacles)
                {
                    if (IsPointInsidePolygon(point, obs.points))
                    {
                        obstacleBlockedPoints[idx] = true;
                        break;
                    }
                }
            }
        }
        
        int blockedCount = 0;
        for (int i = 0; i < total; i++)
        {
            if (obstacleBlockedPoints[i]) blockedCount++;
        }
        
        Debug.Log($"🔒 Đã tính trước {blockedCount}/{total} điểm nằm trong vật cản ({(blockedCount*100f/total):F2}%)");
    }
    
    // Kiểm tra điểm có nằm trong polygon không (Ray casting algorithm)
    private bool IsPointInsidePolygon(Vector2 point, Vector2[] polygon)
    {
        int n = polygon.Length;
        bool inside = false;
        
        for (int i = 0, j = n - 1; i < n; j = i++)
        {
            if (((polygon[i].y > point.y) != (polygon[j].y > point.y)) &&
                (point.x < (polygon[j].x - polygon[i].x) * (point.y - polygon[i].y) / 
                (polygon[j].y - polygon[i].y) + polygon[i].x))
            {
                inside = !inside;
            }
        }
        
        return inside;
    }

    public void DisplayInfoGraph(float iter)
    {
        int i = (int)iter - 1;

        
        // Cập nhật coverage visualization
        if (coverageVisualizer != null)
        {
            coverageVisualizer.UpdateCoverage(SolutionsList[i]);
        }
        SetStationPositions(SolutionsList[i]);

        UI.Instance.UpdateInfoLine(i + 1, FitnessValuesList[i], LineGraphPoints[i]);
    }

    

    public void Evaluate(Particle p)
    {
        int total = areaL * areaW;
        BitArray coveredBits = new BitArray(total);
        int coveredCount = 0;

        float offsetX = -areaL / 2f;
        float offsetY = -areaW / 2f;

        foreach (var s in p.pos)
        {
            int xMin = Mathf.Max(0, Mathf.FloorToInt(s.x - stationRadius - offsetX));
            int xMax = Mathf.Min(areaL - 1, Mathf.CeilToInt(s.x + stationRadius - offsetX));
            int yMin = Mathf.Max(0, Mathf.FloorToInt(s.y - stationRadius - offsetY));
            int yMax = Mathf.Min(areaW - 1, Mathf.CeilToInt(s.y + stationRadius - offsetY));

            for (int y = yMin; y <= yMax; y++)
            {
                for (int x = xMin; x <= xMax; x++)
                {
                    int idx = y * areaL + x;
                    if (coveredBits[idx]) continue;
                    
                    // Bỏ qua điểm nằm trong vật cản (đã tính trước)
                    if (useObstacles && obstacleBlockedPoints != null && obstacleBlockedPoints[idx])
                        continue;

                    Vector2 sample = new Vector2(offsetX + x + 0.5f, offsetY + y + 0.5f);
                    float sqrDist = (s - sample).sqrMagnitude;
                    
                    if (sqrDist <= stationRadius * stationRadius)
                    {
                        // Kiểm tra raycast: có vật cản chắn giữa trạm và điểm sample không?
                        if (useObstacles && IsBlockedByObstacle(s, sample))
                        {
                            // Bị chắn từ station hiện tại, bỏ qua
                            continue; 
                        }
                        
                        coveredBits[idx] = true;
                        coveredCount++;
                    }
                }
            }
        }

        float fitness = (float)coveredCount / total;

       
        p.fitness = Mathf.Clamp01(fitness);
        if (p.fitness > p.pBestFitness)
        {
            p.pBestFitness = p.fitness;
            p.pBest = new List<Vector2>(p.pos);
        }
    }

    // Kiểm tra xem có vật cản nào chắn giữa 2 điểm không
    private bool IsBlockedByObstacle(Vector2 from, Vector2 to)
    {
        // Sử dụng Physics2D Raycast để detect collision với obstacles
        Vector2 direction = to - from;
        float distance = direction.magnitude;
        
        if (distance < 0.01f) return false;
        
        // Raycast từ station đến sample point
        RaycastHit2D hit = Physics2D.Raycast(from, direction.normalized, distance, LayerMask.GetMask("Obstacle"));
        
        return hit.collider != null;
    }

    // =====================================================
    // Lực né vật cản
    // =====================================================
    public Vector2 CalculateAvoidanceForce(Vector2 pos)
    {
        Vector2 force = Vector2.zero;

        if (!useObstacles) return force;

        foreach (var obs in Obstacles)
        {
            float dist = Vector2.Distance(pos, obs.Center);
            if (dist < avoidanceRange && dist > 0.01f)
            {
                Vector2 dir = (pos - obs.Center).normalized;
                float strength = avoidanceStrength * (1f - dist / avoidanceRange);
                force += dir * strength;
            }
        }

        return force;
    }


    // Đặt vị trí ban đầu
    public void SetStationPositions(List<Vector2> list)
    {
        if (list.Count == 0) return;

        int count = Math.Min(station_num, list.Count);
        float halfL = areaL / 2f;
        float halfW = areaW / 2f;

        for (int i = 0; i < count; i++)
        {
            Vector2 target = list[i];
            Stations_List[i].SetPosition(target);
        }
    }

    //save and load positions

    public void SaveInitial(List<List<Vector2>> list)
    {
        // Xóa file cũ nếu có
        if (File.Exists(filePath))
            File.Delete(filePath);

        // Tạo DataStruc và gán dữ liệu
        DataStruc data = new DataStruc();
        
        // Chuyển đổi List<List<Vector2>> sang List<Vector2Group>
        data.positionGroups = new List<DataStruc.Vector2Group>();
        foreach (var subList in list)
        {
            data.positionGroups.Add(new DataStruc.Vector2Group { points = subList });
        }
        
        data.areaL = areaL;
        data.areaW = areaW;
        data.station_num = station_num;
        data.stationRadius = stationRadius;
        data.populationSize = populationSize;
        data.maxIterations = maxIterations;
        data.w = w;
        data.c1 = c1;
        data.c2 = c2;

        // Lưu thông tin obstacles nếu có
        if (useObstacles && Obstacles != null && Obstacles.Count > 0)
        {
            data.obstacles = new List<DataStruc.ObstacleData>();
            foreach (var obs in Obstacles)
            {
                if (obs != null && obs.points != null)
                {
                    data.obstacles.Add(new DataStruc.ObstacleData
                    {
                        vertices = obs.points
                    });
                }
            }
        }

        // Chuyển sang JSON
        string json = JsonUtility.ToJson(data, true);

        // Ghi ra file
        File.WriteAllText(filePath, json);
        Debug.Log($"✅ Đã lưu vào: {filePath} ({data.positionGroups.Count} groups, {data.obstacles?.Count ?? 0} obstacles)");
    }

    public List<List<Vector2>> LoadInitial()
    {
        if (!File.Exists(filePath))
        {
            Debug.LogWarning("⚠️ File chưa tồn tại!");
            return new List<List<Vector2>>();
        }

        string json = File.ReadAllText(filePath);
        dataStruc = JsonUtility.FromJson<DataStruc>(json);

        // Nếu đọc lỗi hoặc trống
        if (dataStruc == null || dataStruc.positionGroups == null)
        {
            Debug.LogWarning("⚠️ File rỗng hoặc sai cấu trúc!");
            return new List<List<Vector2>>();
        }

        // Load các tham số từ file
        areaL = dataStruc.areaL;
        areaW = dataStruc.areaW;
        station_num = dataStruc.station_num;
        stationRadius = dataStruc.stationRadius;
        populationSize = dataStruc.populationSize;
        maxIterations = dataStruc.maxIterations;
        w = dataStruc.w;
        c1 = dataStruc.c1;
        c2 = dataStruc.c2;

        // Chuyển đổi positionGroups sang List<List<Vector2>>
        List<List<Vector2>> result = new List<List<Vector2>>();
        foreach (var g in dataStruc.positionGroups)
        {
            result.Add(g.points);
        }

        Debug.Log($"✅ Đã load {result.Count} nhóm Vector2 và {dataStruc.obstacles?.Count ?? 0} vật cản");
        return result;
    }

    void SaveFitnessValues(List<float> list)
    {
        // Xóa file cũ nếu tồn tại
        if (File.Exists(fitnessFilePath))
        {
            File.Delete(fitnessFilePath);
        }

        string csvContent = "Iteration,Fitness\n";
        for (int i = 0; i < list.Count; i++)
        {
            csvContent += $"{i + 1},{list[i]:F4}\n";
        }
        File.WriteAllText(fitnessFilePath, csvContent);
    }




    private IEnumerator SetUp()
    {
        
        //PSO
       
        useGA = false;
        optimizer = new PSO();
        optimizer.Initialize();

        isOptimizing = true;

        UI.Instance.GenNewLine("PSO");

        StartCoroutine(RunOptimization());

        yield return new WaitUntil(() => isOptimizing == false);
        
        // record fitness values
        PSO_FitnessValues = new List<float>(FitnessValuesList);

        // record runtime
        PSO_RunTimes = new List<float>(runTimes);
        PSO_TotalRunTime.Add(timeOptimization);

        FitnessValuesList.Clear();
        LineGraphPoints.Clear();
        SolutionsList.Clear();
        runTimes.Clear();



        //ECPPSO
       
        useGA = false;
        useSE = true;
        useNEP = true;
        optimizer = new ECPPSO();
        optimizer.Initialize();

        isOptimizing = true;

        UI.Instance.GenNewLine("ECPPSO");

        StartCoroutine(RunOptimization());

        yield return new WaitUntil(() => isOptimizing == false);

        // record fitness values
        ECPPSO_FitnessValues = new List<float>(FitnessValuesList);

        // record runtime
        ECPPSO_RunTimes = new List<float>(runTimes);
        ECPPSO_TotalRunTime.Add(timeOptimization);

        FitnessValuesList.Clear();
        LineGraphPoints.Clear();
        SolutionsList.Clear();
        runTimes.Clear();


        //ECPPSO + GA
        useGA = true;
        optimizer = new ECPPSO();
        optimizer.Initialize();

        isOptimizing = true;

        UI.Instance.GenNewLine("ECPPSO + GA");

        StartCoroutine(RunOptimization());

        yield return new WaitUntil(() => isOptimizing == false);

        // record fitness values
        ECPPSO_GA_FitnessValues = new List<float>(FitnessValuesList);

        // record runtime
        ECPPSO_GA_RunTimes = new List<float>(runTimes);
        ECPPSO_GA_TotalRunTime.Add(timeOptimization);
        
        FitnessValuesList.Clear();
        LineGraphPoints.Clear();
        SolutionsList.Clear();
        runTimes.Clear();


        // Save all results
        //Save(fitnessFilePath,GA_FitnessValues,PSO_FitnessValues, ECPPSO_FitnessValues, PSO_GA_FitnessValues, ECPPSO_GA_FitnessValues, ECPPSO_SE_GA_FitnessValues, ECPPSO_NEP_GA_FitnessValues);
        Save(RunTimeFilePath,PSO_RunTimes, ECPPSO_RunTimes, ECPPSO_GA_RunTimes);

        SaveWithObstacles(PSO_FitnessValues, ECPPSO_FitnessValues, ECPPSO_GA_FitnessValues);
    }


    void Save(string filePath, List<float> PSO, List<float> ECPPSO, List<float> ECPPSO_GA)
    {
        // Xóa file cũ nếu tồn tại
        if (File.Exists(filePath))
        {
            File.Delete(filePath);
        }

        string csvContent = "Iteration,PSO,ECPPSO,ECPPSO_GA\n";
        int maxCount = Math.Max(PSO.Count, Math.Max(ECPPSO.Count, ECPPSO_GA.Count));
        for (int i = 0; i < maxCount; i++)  
        {
          
            string psoValue = i < PSO.Count ? PSO[i].ToString("F4") : "";
            string ecppsoValue = i < ECPPSO.Count ? ECPPSO[i].ToString("F4") : "";
            string ecppsoGaValue = i < ECPPSO_GA.Count ? ECPPSO_GA[i].ToString("F4") : "";

            csvContent += $"{i + 1},{psoValue},{ecppsoValue},{ecppsoGaValue}\n";
        }
        File.WriteAllText(filePath, csvContent);
    }

    void SaveWithObstacles(List<float> PSO, List<float> ECPPSO, List<float> ECPPSO_GA)
    {
        // Xóa file cũ nếu tồn tại
        if (File.Exists(fitnessFilePath))
        {
            File.Delete(fitnessFilePath);
        }

        string csvContent = "Iteration, PSO,ECPPSO,ECPPSO_GA\n";
        int maxCount = Math.Max(PSO.Count, Math.Max(ECPPSO.Count, ECPPSO_GA.Count));
        for (int i = 0; i < maxCount; i++)
        {
            string psoValue = i < PSO.Count ? PSO[i].ToString("F4") : "";
            string ecppsoValue = i < ECPPSO.Count ? ECPPSO[i].ToString("F4") : "";
            string ecppsoGaValue = i < ECPPSO_GA.Count ? ECPPSO_GA[i].ToString("F4") : "";
           
            csvContent += $"{i + 1},{psoValue},{ecppsoValue},{ecppsoGaValue}\n";
        }
        File.WriteAllText(fitnessFilePath, csvContent);
    }

}

[Serializable]
public class Vector2Group
{
    public List<Vector2> points;
}

[Serializable]
public class Vector2GroupListWrapper
{
    public List<Vector2Group> groups;
}

public class RecordData
{
    public List<float> FitnessValues;
}




