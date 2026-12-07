using System;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace TerrainNavigation.EditorTools
{
    public static class PlayScene
    {
        // Unity -batchmode -executeMethod TerrainNavigation.EditorTools.PlayScene.Run -scene Assets/Scenes/X.unity
        // Without -quit: stays in Play until the caller kills the process.
        public static void Run()
        {
            var args = Environment.GetCommandLineArgs();
            EditorSceneManager.OpenScene(args[Array.IndexOf(args, "-scene") + 1]);
            EditorApplication.playModeStateChanged += s =>
            {
                // uncapped batch-mode frames would take CPU from the three Nav2 stacks
                if (s == PlayModeStateChange.EnteredPlayMode) Application.targetFrameRate = 60;
            };
            EditorApplication.EnterPlaymode();
        }
    }
}
