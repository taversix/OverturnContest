import rospy
import sys
# 导入“删除模型服务”和“获取世界类型”的消息类型
from gazebo_msgs.srv import DeleteModel, GetWorldProperties

""" 
服务：/gazebo/get_world_properties
类型：gazebo_msgs/GetWorldProperties.srv
消息定义：
---
float64 sim_time          # 当前仿真时间（秒）
string[] model_names      # 世界中所有模型的名称列表
bool rendering_enabled    # 是否开启了图形渲染（GUI）
bool success              # 调用是否成功
string status_message     # 状态说明信息
======================================================
服务：/gazebo/delete_model
类型gazebo_msgs/DeleteModel
消息定义：
string model_name          # 欲删除的 Gazebo 模型名称
---
bool success               # 删除是否成功
string status_message      # 状态消息（若可用）
"""

# 启动
rospy.logwarn("放下屠刀，立地成佛。\n板板这么可爱，为什么要杀板板 :(")
# 创建 GetWorldProperties 客户端 和 DeleteModel 客户端
get_prop_client = rospy.ServiceProxy('/gazebo/get_world_properties', GetWorldProperties)
del_model_client = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
# 等待服务可用
rospy.logwarn("正在等待服务可用...")
get_prop_client.wait_for_service()
del_model_client.wait_for_service()
rospy.logwarn("OK，连上了说是")

# 请求服务：获得世界数据
res = get_prop_client()
# 处理 Response
if not res.success:
    rospy.logwarn("获取世界属性失败！")
    sys.exit(1) # 退出码 1
# 获得所有模型的名称
model_names = res.model_names
# 遍历，符合条件就加入列表
results = []
for name in model_names:
    # 以 "fruit"/"vage"/"dessert" 开头的
    # vegetable
    if name.startswith(('fruit', 'vage', 'dessert')):
        results.append(name)
rospy.logwarn("检测到模型：%s", ', '.join(results))

# 判断是否至少为 3 个
if(len(results) < 3):
    rospy.logwarn("模型数量异常！我先走了你自己看着办吧")
    sys.exit(1)

# 产出模型
for result in results:
    res = del_model_client(result)
    rospy.logwarn("删除 %s 模型%s", result, "成功" if res.success else "失败")



