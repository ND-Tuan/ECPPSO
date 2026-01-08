using System.Collections.Generic;
using UnityEngine;
using System.Linq;
using System.Collections;

public class PSO : IOptimizer
{

    private int areaL, areaW;
    private float radius, r2;
    private int stationNum;
    private int populationSize;
    private float w = 0.4f, c1 = 2f, c2 = 2f;

    private List<Particle> population;
    private Particle gBest;
    private float globalBestFitness = -1f;
    private int iteration = 1;
    private int maxIterations = 200;



    private float vmax; // giới hạn vận tốc
    private List<List<Vector2>> initialPositions = new List<List<Vector2>>();

    // =====================================================
    // Init
    // =====================================================
    public void Initialize()
    {
        //Load giá trị từ Controller
        populationSize  = Controller.Instance.populationSize;
        stationNum      = Controller.Instance.station_num;
        areaL           = Controller.Instance.areaL;
        areaW           = Controller.Instance.areaW;
        
        // Nếu dùng bán kính ngẫu nhiên, dùng maxRadius cho vận tốc
        radius          = Controller.Instance.useRandomRadius 
            ? Controller.Instance.maxRadius 
            : Controller.Instance.stationRadius;
            
        w               = Controller.Instance.w;
        c1              = Controller.Instance.c1*0.5f;
        c2              = Controller.Instance.c2*0.5f;
        maxIterations   = Controller.Instance.maxIterations;

        r2 = radius * radius;
        vmax = radius;

        //  Load/Gen vị trí ban đầu
        if (Controller.Instance.testType == Controller.TestType.LoadInit)
            initialPositions = Controller.Instance.LoadInitial();
        else
            initialPositions.Clear();

        // Tạo quần thể
        population = new List<Particle>();
        for (int i = 0; i < populationSize; i++)
        {
            // Tạo cá thể mới
            var p = new Particle(stationNum);

            // Gán vị trí ban đầu
            if (Controller.Instance.testType == Controller.TestType.LoadInit)
            {
                p.pos = initialPositions[i];
            }
            else
            {
                // Khởi tạo dựa trên initMode
                switch (Controller.Instance.initMode)
                {
                    case Controller.InitMode.Uniform:
                        InitializationStrategy.InitializeUniform(p, stationNum, areaL, areaW);
                        break;
                    case Controller.InitMode.Clustered:
                        InitializationStrategy.InitializeClustered(p, stationNum, areaL, areaW, radius);
                        break;
                    case Controller.InitMode.Gaussian:
                        InitializationStrategy.InitializeGaussian(p, stationNum, areaL, areaW);
                        break;
                    case Controller.InitMode.Grid:
                        InitializationStrategy.InitializeGrid(p, stationNum, areaL, areaW);
                        break;
                }
                
                initialPositions.Add(new List<Vector2>(p.pos));
            }

            // Đánh giá fitness ban đầu
            Controller.Instance.Evaluate(p);
            p.pBest = new List<Vector2>(p.pos);
            p.pBestFitness = p.fitness;
            population.Add(p);
        }

        Controller.Instance.SetStationPositions(population[0].pos);

        // Xếp hạng quần thể và chọn gBest
        gBest = population.OrderByDescending(p => p.fitness).First();
        
        // Lưu vị trí ban đầu nếu là RandomInit
        if (Controller.Instance.testType == Controller.TestType.RandomInit && Controller.Instance.AutoSaveInitial)
            Controller.Instance.SaveInitial(initialPositions);
    }





    // =====================================================
    // Run iteration
    // =====================================================
    public void RunIteration()
    {
        foreach (var p in population)
        {
            for (int i = 0; i < stationNum; i++)
            {
                float r1 = Random.value;
                float r2r = Random.value;

                Vector2 inertia = w * p.vel[i];
                Vector2 cognitive = c1 * r1 * (p.pBest[i] - p.pos[i]);
                Vector2 social = c2 * r2r * (gBest.pos[i] - p.pos[i]);
                Vector2 avoidance = Controller.Instance.CalculateAvoidanceForce(p.pos[i]);

                Vector2 v = inertia + cognitive + social + avoidance;

                // giới hạn vận tốc
                v = Vector2.ClampMagnitude(v, vmax);

                Vector2 newPos = p.pos[i] + v;

                // bounce biên
                if (newPos.x > areaL / 2f || newPos.x < -areaL / 2f)
                {
                    v.x *= -0.5f;
                    newPos.x = Mathf.Clamp(newPos.x, -areaL / 2f, areaL / 2f);
                }
                if (newPos.y > areaW / 2f || newPos.y < -areaW / 2f)
                {
                    v.y *= -0.5f;
                    newPos.y = Mathf.Clamp(newPos.y, -areaW / 2f, areaW / 2f);
                }

                if (Controller.Instance.useObstacles && Controller.Instance.Obstacles != null)
                {
                    foreach (var obs in Controller.Instance.Obstacles)
                    {
                        if (obs == null) continue;
                       
                        if (obs.Contains(newPos))
                        {
                            float dist;
                            Vector2 normal = obs.GetClosestEdgeNormal(newPos, out dist);
                            
                            if (normal.sqrMagnitude < 1e-6f)
                            {
                                // Đẩy ra từ tâm vật cản
                                normal = (newPos - obs.Center).normalized;
                            }
                            
                            // Đẩy ra ngoài với khoảng cách nhỏ (chỉ đủ thoát khỏi vật cản)
                            float penetrationDepth = Mathf.Abs(dist);
                            float minClearance = 0.1f; // buffer nhỏ để không dính viền
                            newPos = newPos + normal * (penetrationDepth + minClearance);
                            
                            // Trượt dọc theo viền: loại bỏ thành phần velocity vuông góc với viền
                            float normalVel = Vector2.Dot(v, normal);
                            if (normalVel < 0) // velocity đang hướng vào vật cản
                            {
                                // Chỉ giữ lại thành phần song song với viền (tangent)
                                v = v - normalVel * normal;
                                v *= 0.8f; // giảm tốc nhẹ khi va chạm
                            }
                        }
                    }

                }

                p.vel[i] = v;
                p.pos[i] = newPos;

            }

            Controller.Instance.Evaluate(p);
        }

        if (Controller.Instance.useGA) GA.ApplyGeneticEvolution(population);

        // ✅ update gBest toàn cục
        var candidate = population.OrderByDescending(p => p.fitness).First();
        if (candidate.fitness > gBest.fitness)
        {
            gBest = candidate;
        }

        iteration++;
    }

    public List<Vector2> GetBestSolution() => new List<Vector2>(gBest.pos);
    public float GetBestCoverage() => gBest.fitness * 100f;
}
