package com.carpilot.android

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import com.carpilot.android.ui.CarPilotApp
import com.carpilot.android.ui.theme.CarPilotTheme

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContent {
            CarPilotTheme {
                CarPilotApp()
            }
        }
    }
}
