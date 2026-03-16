package com.dlut.drone

import android.os.Bundle
import android.util.Log
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Add
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.util.*

class MainActivity : ComponentActivity() {
    private val tag = "UAV_PLANNER"
    private lateinit var gwoPlanner: GWOUAVPlanner

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        gwoPlanner = GWOUAVPlanner()

        setContent {
            MaterialTheme {
                Surface(
                    modifier = Modifier.fillMaxSize(),
                    color = MaterialTheme.colorScheme.background
                ) {
                    UAVPlannerUI()
                }
            }
        }
    }

    @Composable
    fun UAVPlannerUI() {
        // 算法模式：TSP（多点遍历） / GWO（两点避障）
        var algorithmMode by remember { mutableStateOf("TSP") }
        // TSP 模式状态（使用不可变集合消除警告）
        var inputText by remember { mutableStateOf("") }
        var pointList by remember { mutableStateOf(listOf<Point>()) }
        var tspOriginalResult by remember { mutableStateOf("") }
        var tspPlannedResult by remember { mutableStateOf("") }
        var tspTotalDistance by remember { mutableStateOf("") }
        // GWO 模式状态
        var startPoint by remember { mutableStateOf("10,10,25") }
        var endPoint by remember { mutableStateOf("500,500,300") }
        var middlePointNum by remember { mutableStateOf("10") }
        var isOptimizing by remember { mutableStateOf(false) }
        var gwoPath by remember { mutableStateOf(listOf<Point>()) }
        var gwoTotalDistance by remember { mutableStateOf("") }

        val coroutineScope = rememberCoroutineScope()

        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(20.dp),
            horizontalAlignment = Alignment.CenterHorizontally
        ) {
            // 标题
            Text("无人机路径规划器", fontSize = 22.sp, modifier = Modifier.padding(bottom = 16.dp))

            // 算法切换 Tab
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.Center) {
                Button(
                    onClick = { algorithmMode = "TSP" },
                    colors = if (algorithmMode == "TSP") ButtonDefaults.buttonColors()
                    else ButtonDefaults.buttonColors(containerColor = MaterialTheme.colorScheme.surface)
                ) {
                    Text("TSP 多点遍历")
                }
                Spacer(Modifier.width(10.dp))
                Button(
                    onClick = { algorithmMode = "GWO" },
                    colors = if (algorithmMode == "GWO") ButtonDefaults.buttonColors()
                    else ButtonDefaults.buttonColors(containerColor = MaterialTheme.colorScheme.surface)
                ) {
                    Text("GWO 避障优化")
                }
            }

            Spacer(Modifier.height(16.dp))

            if (algorithmMode == "TSP") {
                // ========== TSP 模式界面 ==========
                Text("📌 输入多个三维坐标（格式：x,y,z）", fontSize = 16.sp)
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(10.dp)
                ) {
                    OutlinedTextField(
                        value = inputText,
                        onValueChange = { inputText = it },
                        label = { Text("例：0,0,0 或 2.5,1.0,3.0") },
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                        modifier = Modifier.weight(1f)
                    )
                    IconButton(onClick = {
                        val point = parse3DInputToPoint(inputText)
                        if (point != null) {
                            // 不可变集合更新方式（消除警告）
                            pointList = pointList + point
                            inputText = ""
                            Toast.makeText(this@MainActivity, "已添加：${point}", Toast.LENGTH_SHORT).show()
                        } else {
                            Toast.makeText(this@MainActivity, "格式错误！请输入 x,y,z", Toast.LENGTH_SHORT).show()
                        }
                    }) {
                        Icon(Icons.Default.Add, contentDescription = "添加坐标")
                    }
                }

                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                    Button(
                        onClick = {
                            if (pointList.size < 2) {
                                Toast.makeText(this@MainActivity, "至少添加2个坐标点！", Toast.LENGTH_SHORT).show()
                                return@Button
                            }
                            val plannedPath = TSPPlanner.planPath(ArrayList(pointList))
                            tspOriginalResult = "原始航点：\n${pointList.joinToString("\n")}"
                            tspPlannedResult = "规划路径：\n${plannedPath.joinToString("\n")}"
                            // 指定Locale消除警告
                            tspTotalDistance = String.format(Locale.US, "📏 总路径长度：%.2f 米", calculateTotalDistance(plannedPath))
                        },
                        modifier = Modifier.weight(1f)
                    ) {
                        Text("开始 TSP 规划")
                    }
                    Button(
                        onClick = {
                            pointList = emptyList()
                            tspOriginalResult = ""
                            tspPlannedResult = ""
                            tspTotalDistance = ""
                        },
                        modifier = Modifier.weight(1f),
                        colors = ButtonDefaults.buttonColors(containerColor = MaterialTheme.colorScheme.error)
                    ) {
                        Text("清空", color = MaterialTheme.colorScheme.onError)
                    }
                }

                Spacer(Modifier.height(16.dp))

                // TSP 结果显示
                LazyColumn(
                    modifier = Modifier.fillMaxSize(),
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    item { Text(tspOriginalResult, fontSize = 14.sp) }
                    item { Text(tspPlannedResult, fontSize = 14.sp, color = MaterialTheme.colorScheme.primary) }
                    item { Text(tspTotalDistance, fontSize = 16.sp, color = MaterialTheme.colorScheme.secondary) }
                }
            } else {
                // ========== GWO 模式界面 ==========
                Text("🛡️ 两点间避障路径规划（GWO 算法）", fontSize = 16.sp)

                OutlinedTextField(
                    value = startPoint,
                    onValueChange = { startPoint = it },
                    label = { Text("起点坐标（x,y,z）") },
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    modifier = Modifier.fillMaxWidth(),
                    singleLine = true
                )
                Spacer(Modifier.height(8.dp))
                OutlinedTextField(
                    value = endPoint,
                    onValueChange = { endPoint = it },
                    label = { Text("终点坐标（x,y,z）") },
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    modifier = Modifier.fillMaxWidth(),
                    singleLine = true
                )
                Spacer(Modifier.height(8.dp))
                OutlinedTextField(
                    value = middlePointNum,
                    onValueChange = { middlePointNum = it },
                    label = { Text("中间点数量（默认10）") },
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    modifier = Modifier.fillMaxWidth(),
                    singleLine = true
                )

                Spacer(Modifier.height(16.dp))

                Button(
                    onClick = {
                        coroutineScope.launch {
                            isOptimizing = true
                            try {
                                val start = parse3DInputToPoint(startPoint) ?: throw IllegalArgumentException("起点格式错误")
                                val end = parse3DInputToPoint(endPoint) ?: throw IllegalArgumentException("终点格式错误")
                                val num = middlePointNum.toInt()
                                val customPlanner = GWOUAVPlanner(start, end, num)
                                val path = withContext(Dispatchers.Default) {
                                    customPlanner.optimizePath(50, 100)
                                }
                                gwoPath = path
                                // 指定Locale消除警告
                                gwoTotalDistance = String.format(Locale.US, "总路径长度：%.2f 米", customPlanner.calculatePathTotalDistance(path))
                                Toast.makeText(this@MainActivity, "GWO 优化完成！", Toast.LENGTH_SHORT).show()
                            } catch (_: Exception) {
                                // 未使用参数改为_消除警告
                                Toast.makeText(this@MainActivity, "输入错误，请检查格式", Toast.LENGTH_SHORT).show()
                            } finally {
                                isOptimizing = false
                            }
                        }
                    },
                    modifier = Modifier.fillMaxWidth(),
                    enabled = !isOptimizing
                ) {
                    if (isOptimizing) {
                        CircularProgressIndicator(modifier = Modifier.size(20.dp), strokeWidth = 2.dp)
                        Spacer(Modifier.width(10.dp))
                    }
                    Text(if (isOptimizing) "优化中..." else "开始 GWO 避障规划")
                }

                Spacer(Modifier.height(16.dp))

                // GWO 结果显示
                if (gwoTotalDistance.isNotEmpty()) {
                    Text(gwoTotalDistance, fontSize = 16.sp, color = MaterialTheme.colorScheme.primary)
                    Spacer(Modifier.height(8.dp))
                }
                if (gwoPath.isNotEmpty()) {
                    Text("✅ 优化后路径：", fontSize = 16.sp)
                    LazyColumn(
                        modifier = Modifier.fillMaxSize(),
                        verticalArrangement = Arrangement.spacedBy(4.dp)
                    ) {
                        items(gwoPath.size) { idx ->
                            val p = gwoPath[idx]
                            val label = when (idx) {
                                0 -> "起点"
                                gwoPath.size - 1 -> "终点"
                                else -> "中间点$idx"
                            }
                            Text("$label：$p", fontSize = 14.sp)
                        }
                    }
                }
            }
        }
    }

    // 解析三维输入为 Point
    private fun parse3DInputToPoint(input: String): Point? {
        if (input.isBlank()) return null
        val parts = input.split(",").map { it.trim() }
        return when (parts.size) {
            2 -> try { Point(parts[0].toDouble(), parts[1].toDouble(), 0.0) } catch (_: Exception) { null }
            3 -> try { Point(parts[0].toDouble(), parts[1].toDouble(), parts[2].toDouble()) } catch (_: Exception) { null }
            else -> null
        }
    }

    // 计算 TSP 路径总长度
    private fun calculateTotalDistance(path: List<Point>): Double {
        var total = 0.0
        for (i in 0 until path.size - 1) {
            total += DistanceUtil.calculateDistance(path[i], path[i + 1])
        }
        return total
    }
}