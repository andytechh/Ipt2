import { useRouter } from "expo-router";
import { StatusBar } from "expo-status-bar";
import { ScrollView, Text, TouchableOpacity, View } from "react-native";

const projects = [
  {
    id: 1,
    name: "Tourism Information Management System",
    description:
      "A web-based system for managing tourism information and bookings",
  },
  {
    id: 2,
    name: "Portfolio Website",
    description: "Personal portfolio built with React Native",
  },
  {
    id: 3,
    name: "MedAssist Ai",
    description:
      "AI-powered medical assistant for symptom checking and health advice",
  },
  {
    id: 4,
    name: "Weather Dashboard",
    description: "Real-time weather tracking app",
  },
  {
    id: 5,
    name: "E-commerce Website",
    description: "Online marketplace for clothing products",
  },
  {
    id: 6,
    name: "ExpenEase App",
    description: "Personal finance management app",
  },
];

export default function Projects() {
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
          <Text className="text-2xl font-bold text-gray-800">My Projects</Text>
        </View>
      </View>

      <ScrollView className="flex-1 px-6 pt-6 ">
        <View className="space-y-4 gap-2">
          {projects.map((project) => (
            <View
              key={project.id}
              className="bg-white p-5 rounded-xl shadow-md border border-gray-100"
            >
              <Text className="text-xl font-bold text-gray-800 mb-2">
                {project.name}
              </Text>
              <Text className="text-gray-600">{project.description}</Text>
            </View>
          ))}
        </View>
      </ScrollView>
    </View>
  );
}
