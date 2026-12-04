package com.example.motioncore_mobile

import io.flutter.embedding.android.FlutterActivity


import android.app.Activity
import android.content.ActivityNotFoundException
import android.content.Intent
import android.speech.RecognizerIntent
import io.flutter.embedding.engine.FlutterEngine
import io.flutter.plugin.common.MethodChannel

class MainActivity : FlutterActivity() {
    private val voiceRequest = 4251
    private var pending: MethodChannel.Result? = null

    override fun configureFlutterEngine(flutterEngine: FlutterEngine) {
        super.configureFlutterEngine(flutterEngine)
        MethodChannel(flutterEngine.dartExecutor.binaryMessenger, "motioncore/voice")
            .setMethodCallHandler { call, reply ->
                when {
                    call.method != "listen" -> reply.notImplemented()
                    pending != null -> reply.error("busy", "Voice input is already open.", null)
                    else -> {
                        val language = call.argument<String>("language") ?: "en-US"
                        val prompt = if (language == "zh-CN") {
                            "请说：拿起百事可乐，或者，请把它放下"
                        } else {
                            "Say: Pick up Pepsi, or Please place it"
                        }

                        val intent = Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH)
                            .putExtra(
                                RecognizerIntent.EXTRA_LANGUAGE_MODEL,
                                RecognizerIntent.LANGUAGE_MODEL_FREE_FORM
                            )
                            .putExtra(RecognizerIntent.EXTRA_LANGUAGE, language)
                            .putExtra(RecognizerIntent.EXTRA_PROMPT, prompt)
                        pending = reply
                        try {
                            startActivityForResult(intent, voiceRequest)
                        } catch (error: ActivityNotFoundException) {
                            pending = null
                            reply.error("unavailable", "Enable an Android speech recognition service.", null)
                        }
                    }
                }
            }
    }

    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        super.onActivityResult(requestCode, resultCode, data)
        if (requestCode == voiceRequest) {
            val words = data?.getStringArrayListExtra(RecognizerIntent.EXTRA_RESULTS)?.firstOrNull()
            pending?.success(if (resultCode == Activity.RESULT_OK) words else null)
            pending = null
        }
    }
}
