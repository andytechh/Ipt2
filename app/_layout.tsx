import { Stack } from "expo-router";
import "../global.css";

export default function Layout() {
  return (
    <Stack>
      <Stack.Screen
        name="index"
        options={{
          title: "Home",
          headerShown: false,
        }}
      />
      <Stack.Screen
        name="projects"
        options={{
          title: "Projects",
          headerShown: false,
        }}
      />
      <Stack.Screen
        name="skills"
        options={{
          title: "Skills",
          headerShown: false,
        }}
      />
    </Stack>
  );
}
