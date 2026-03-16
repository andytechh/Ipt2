import { useRouter } from "expo-router";
import { StatusBar } from "expo-status-bar";
import { Text, TouchableOpacity, View } from "react-native";

export default function Home() {
  const router = useRouter();

  return (
    <View className="flex-1 bg-gray-50">
      <StatusBar style="dark" />

      <View className="flex-1 justify-center items-center px-6">
        <View className="items-center mb-12 justify-center">
          <View className="w-32 h-32 rounded-full bg-blue-500 justify-center items-center mb-4 shadow-lg">
            <Text className="text-white text-4xl font-bold">AL</Text>
          </View>

          <Text className="text-3xl font-bold text-gray-800 mb-2">
            Andy G. Lazarte
          </Text>

          <Text className="text-lg text-gray-600 font-medium">
            BSIT 3rd Yr, FullStack Web & Mobile Developer
          </Text>
        </View>

        <View className="w-full space-y-4 gap-3">
          <TouchableOpacity
            onPress={() => router.push("./projects")}
            className="bg-blue-600 py-4 px-6 rounded-xl shadow-lg"
          >
            <Text className="text-white text-center font-semibold text-lg">
              View My Projects
            </Text>
          </TouchableOpacity>

          <TouchableOpacity
            onPress={() => router.push("./skills")}
            className="bg-black py-4 px-6 rounded-xl shadow-lg"
          >
            <Text className="text-white text-center font-semibold text-lg">
              My Skills
            </Text>
          </TouchableOpacity>
        </View>
      </View>
    </View>
  );
}
