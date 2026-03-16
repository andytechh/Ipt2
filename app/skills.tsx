import { useRouter } from "expo-router";
import { StatusBar } from "expo-status-bar";
import { ScrollView, Text, TouchableOpacity, View } from "react-native";

const skills = [
  { id: 1, name: "HTML", level: "Advanced", color: "bg-orange-500" },
  { id: 2, name: "CSS", level: "Advanced", color: "bg-blue-500" },
  { id: 3, name: "JavaScript", level: "Intermediate", color: "bg-yellow-500" },
  { id: 4, name: "React", level: "Advanced", color: "bg-cyan-500" },
  {
    id: 5,
    name: "UI/UX Design",
    level: "Beginner",
    color: "bg-purple-500",
  },
  { id: 6, name: "TypeScript", level: "Intermediate", color: "bg-blue-600" },
  { id: 7, name: "Laravel", level: "Intermediate", color: "bg-green-500" },
  { id: 8, name: "C++", level: "Intermediate", color: "bg-blue-400" },
  { id: 9, name: "MySQL", level: "Intermediate", color: "bg-yellow-400" },
  { id: 10, name: "Git", level: "Intermediate", color: "bg-gray-500" },
];

export default function Skills() {
  const router = useRouter();

  return (
    <View className="flex-1 bg-gray-50">
      <StatusBar style="dark" />

      <View className="pt-12 px-6 pb-4 bg-white border-b border-gray-200">
        <View className="flex-row items-center">
          <TouchableOpacity
            onPress={() => router.back()}
            className="mr-4 bg-gray-100 p-2 rounded-full"
          >
            <Text className="text-xl">←</Text>
          </TouchableOpacity>
          <Text className="text-2xl font-bold text-gray-800">My Skills</Text>
        </View>
      </View>

      <ScrollView className="flex-1 px-6 pt-6">
        <View className="flex-row flex-wrap justify-between">
          {skills.map((skill) => (
            <View key={skill.id} className="w-[48%] mb-4">
              <View className={`${skill.color} p-4 rounded-xl shadow-md`}>
                <Text className="text-white font-bold text-lg mb-1">
                  {skill.name}
                </Text>
                <Text className="text-white text-sm opacity-90">
                  {skill.level}
                </Text>
              </View>
            </View>
          ))}
        </View>
      </ScrollView>
    </View>
  );
}
