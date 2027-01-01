package com.example.nysnetrover.capture

import android.Manifest
import android.content.pm.PackageManager
import android.view.SurfaceHolder
import android.view.SurfaceView
import androidx.activity.compose.BackHandler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.systemBarsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.FilterChip
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import java.util.Locale

private const val AUTO_INTERVAL_MS = 750L

/** Bright enough to read in direct sun, which is where this screen is actually used. */
private val GOOD = Color(0xFF4CD37B)
private val WARN = Color(0xFFFFB020)
private val BAD = Color(0xFFFF5A4E)

/** Loud on purpose: the plain rover app looks identical, and mixing them up in the field costs a walk. */
private val BRAND = Color(0xFF7A3CF0)

@Composable
fun CaptureScreen(
    manager: CaptureManager,
    solverMode: String,
    reportedSigmaM: Double?,
    correctionsConnected: Boolean,
    onExit: () -> Unit,
) {
    val context = LocalContext.current
    val view = LocalView.current
    val scope = rememberCoroutineScope()
    val state by manager.state.collectAsState()
    var hasCamera by remember {
        mutableStateOf(
            ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) ==
                PackageManager.PERMISSION_GRANTED,
        )
    }
    val launcher =
        rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { hasCamera = it }
    var auto by remember { mutableStateOf(false) }
    var locked by remember { mutableStateOf(false) }
    var raw by remember { mutableStateOf(false) }
    var fixAge by remember { mutableStateOf<Double?>(null) }
    var dropped by remember { mutableStateOf(0) }
    var capShutter by remember { mutableStateOf(true) }
    var showSettings by remember { mutableStateOf(false) }

    LaunchedEffect(Unit) { if (!hasCamera) launcher.launch(Manifest.permission.CAMERA) }
    LaunchedEffect(Unit) { manager.recoverUnfinishedSessions() }
    LaunchedEffect(Unit) {
        while (true) {
            fixAge = manager.fixAgeSec()
            dropped = manager.camera?.droppedCount ?: 0
            delay(500L)
        }
    }
    LaunchedEffect(auto, state.recording, state.finishing) {
        while (auto && state.recording && !state.finishing) {
            manager.takePhoto()
            delay(AUTO_INTERVAL_MS)
        }
    }
    DisposableEffect(Unit) {
        view.keepScreenOn = true
        onDispose {
            view.keepScreenOn = false
            // Finish the session rather than lose it when the screen or the app goes away.
            if (!manager.stopFromBackground()) manager.closeCamera()
        }
    }
    // Leaving mid-walk would close the camera under a live session, so require Stop first.
    BackHandler { if (!state.recording) onExit() }

    Surface(modifier = Modifier.fillMaxSize()) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .systemBarsPadding()
                // Without this the controls fall off the bottom of the screen and cannot be reached.
                .verticalScroll(rememberScrollState())
                .padding(horizontal = 12.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Surface(color = BRAND, shape = MaterialTheme.shapes.small, modifier = Modifier.fillMaxWidth()) {
                Text(
                    if (state.recording) "${title(manager)}  ● REC" else title(manager),
                    style = MaterialTheme.typography.titleMedium,
                    fontWeight = FontWeight.Bold,
                    color = Color.White,
                    modifier = Modifier.padding(horizontal = 14.dp, vertical = 10.dp),
                )
            }

            Box(
                Modifier
                    .fillMaxWidth()
                    .height(240.dp)
                    .background(Color.Black),
            ) {
                if (hasCamera) {
                    AndroidView(
                        modifier = Modifier.fillMaxSize(),
                        factory = { ctx ->
                            SurfaceView(ctx).apply {
                                holder.addCallback(object : SurfaceHolder.Callback {
                                    private var opened = false

                                    override fun surfaceCreated(h: SurfaceHolder) {
                                        h.setFixedSize(PREVIEW_WIDTH, PREVIEW_HEIGHT)
                                    }

                                    override fun surfaceChanged(h: SurfaceHolder, format: Int, w: Int, ht: Int) {
                                        // Open only after the buffer has the size the camera supports.
                                        if (!opened && w == PREVIEW_WIDTH && ht == PREVIEW_HEIGHT) {
                                            opened = true
                                            manager.openCamera(h.surface)
                                        }
                                    }

                                    override fun surfaceDestroyed(h: SurfaceHolder) {
                                        opened = false
                                        manager.closeCamera()
                                    }
                                })
                            }
                        },
                    )
                } else {
                    Text(
                        "Camera permission is needed to capture.",
                        color = Color.White,
                        modifier = Modifier.padding(16.dp).align(Alignment.Center),
                    )
                }
            }

            if (manager.comparing) MarkTestPanel(state, manager)

            // The one thing worth knowing at a glance, in the size it deserves.
            if (state.recording) {
                SharpnessPanel(state)
                StationPanel(state, manager)
            }

            PrimaryActions(state, hasCamera, manager, onExit) {
                auto = false
                scope.launch { manager.stop() }
            }

            FixLine(fixAge, solverMode, reportedSigmaM)
            if (!correctionsConnected) {
                Text("Corrections are not connected. Connect Live RTK first.", color = BAD)
            }
            if (state.clockWarning) {
                Text(
                    "This camera does not share the GNSS clock. Photo positions will be unreliable.",
                    color = BAD,
                )
            }
            Counters(state, dropped)

            TextButton(onClick = { showSettings = !showSettings }) {
                Text(if (showSettings) "Hide settings" else "Settings")
            }
            if (showSettings) {
                // Two rows rather than one: four chips do not fit across a phone.
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    FilterChip(
                        selected = auto,
                        onClick = { auto = !auto },
                        label = { Text("Auto 0.75s") },
                    )
                    FilterChip(
                        selected = capShutter,
                        onClick = {
                            capShutter = !capShutter
                            manager.camera?.maxExposureNanos =
                                if (capShutter) PhotogrammetryCamera.DEFAULT_MAX_EXPOSURE_NANOS else 0L
                        },
                        label = { Text("Cap 1/2000") },
                    )
                }
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    FilterChip(
                        selected = locked,
                        onClick = {
                            locked = !locked
                            manager.setExposureLocked(locked)
                        },
                        label = { Text("Lock exposure") },
                    )
                    FilterChip(
                        selected = raw,
                        enabled = manager.camera?.supportsRaw != false,
                        onClick = {
                            raw = !raw
                            manager.setRaw(raw)
                        },
                        label = { Text("RAW") },
                    )
                }
                if (auto && state.stationName != null) {
                    Text(
                        "Auto capture is on at a station. A tripod that is not moving will " +
                            "shoot the same frame over and over.",
                        style = MaterialTheme.typography.bodySmall,
                        color = WARN,
                    )
                }
            }
            state.message?.let { Text(it, style = MaterialTheme.typography.bodySmall) }
        }
    }
}

private fun title(manager: CaptureManager) = if (manager.comparing) "ROVER Q1 TEST" else "ROVER CAPTURE"

/** What the tripod is over, and how the two solvers did. Setup is fixed once a session is running. */
@Composable
private fun MarkTestPanel(state: CaptureUiState, manager: CaptureManager) {
    var setup by remember { mutableStateOf(manager.markSetup) }
    var up by remember { mutableStateOf(setup.antennaUpM?.toString() ?: "") }
    fun save(next: MarkSetup) {
        setup = next
        manager.updateMarkSetup(next)
    }
    Surface(
        color = MaterialTheme.colorScheme.surfaceVariant,
        shape = MaterialTheme.shapes.medium,
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(modifier = Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            if (state.recording) {
                Text(
                    setup.name + (setup.antennaUpM?.let { String.format(Locale.US, ", antenna %.3f m up", it) } ?: ""),
                    style = MaterialTheme.typography.titleMedium,
                )
                Text(
                    state.comparison ?: "Start a station to compare the two solvers here.",
                    style = MaterialTheme.typography.bodyLarge,
                )
            } else {
                OutlinedTextField(
                    value = setup.name,
                    onValueChange = { save(setup.copy(name = it)) },
                    label = { Text("Mark") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedTextField(
                    value = up,
                    onValueChange = {
                        up = it
                        save(setup.copy(antennaUpM = it.trim().toDoubleOrNull()))
                    },
                    label = { Text("Mark up to phone, meters") },
                    isError = up.isNotBlank() && setup.antennaUpM == null,
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedTextField(
                    value = setup.officialNorth,
                    onValueChange = { save(setup.copy(officialNorth = it)) },
                    label = { Text("Official latitude or northing ft (optional)") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedTextField(
                    value = setup.officialEast,
                    onValueChange = { save(setup.copy(officialEast = it)) },
                    label = { Text("Official longitude or easting ft (optional)") },
                    isError = (setup.officialNorth + setup.officialEast).isNotBlank() && setup.officialLatLon() == null,
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
            }
        }
    }
}

/**
 * Sharpness, big, because a soft walk is invisible at the time and fatal afterwards: a dusk walk
 * came back at a 9.5 px median and not one of its 165 walking frames registered in the solve.
 */
@Composable
private fun SharpnessPanel(state: CaptureUiState) {
    val blur = state.lastBlurPx ?: return
    val soft = blur > CaptureManager.MAX_BLUR_PX
    Surface(
        color = if (soft) BAD.copy(alpha = 0.22f) else GOOD.copy(alpha = 0.18f),
        shape = MaterialTheme.shapes.medium,
        modifier = Modifier.fillMaxWidth(),
    ) {
        Column(modifier = Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text(
                String.format(Locale.US, if (soft) "SOFT  %.1f px" else "SHARP  %.1f px", blur),
                style = MaterialTheme.typography.headlineMedium,
                fontWeight = FontWeight.Bold,
                color = if (soft) BAD else GOOD,
            )
            Text(
                if (state.photoCount > 0) {
                    String.format(
                        Locale.US, "%d%% of this session is over %.0f px",
                        100 * state.blurryCount / state.photoCount, CaptureManager.MAX_BLUR_PX,
                    )
                } else {
                    "Waiting for the first shot."
                } + if (soft) "  -  slow down or hold steadier" else "",
                style = MaterialTheme.typography.bodyMedium,
            )
        }
    }
}

/** Station state, large enough to read at arm's length on a tripod in daylight. */
@Composable
private fun StationPanel(state: CaptureUiState, manager: CaptureManager) {
    val st = state.stationName
    val tint = when {
        st == null -> MaterialTheme.colorScheme.surfaceVariant
        state.stationFixed -> GOOD.copy(alpha = 0.18f)
        else -> WARN.copy(alpha = 0.18f)
    }
    Surface(color = tint, shape = MaterialTheme.shapes.medium, modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(
                when {
                    st == null -> "WALKING"
                    state.stationFixed -> String.format(
                        Locale.US, "%s  \u00b1%.2f m", st, state.stationSigmaM ?: 0.0,
                    )
                    else -> String.format(Locale.US, "%s  %d s", st, state.stationSecondsLeft)
                },
                style = MaterialTheme.typography.headlineMedium,
                fontWeight = FontWeight.Bold,
                color = when {
                    st == null -> MaterialTheme.colorScheme.onSurface
                    state.stationFixed -> GOOD
                    else -> WARN
                },
            )
            Text(
                when {
                    st == null -> "Photos take their position from the walking path."
                    state.stationFixed -> "${state.stationPhotoCount} photos share this fix."
                    else -> "Settling. Shoot now; these ${state.stationPhotoCount} photos " +
                        "pick up the fix when it lands."
                },
                style = MaterialTheme.typography.bodyMedium,
            )
            if (st == null) {
                Button(
                    enabled = !state.finishing,
                    onClick = { manager.startStation() },
                    modifier = Modifier.fillMaxWidth().height(56.dp),
                ) { Text("Start station", style = MaterialTheme.typography.titleMedium) }
            } else {
                OutlinedButton(
                    onClick = { manager.endStation() },
                    modifier = Modifier.fillMaxWidth().height(56.dp),
                ) { Text("Leave $st", style = MaterialTheme.typography.titleMedium) }
            }
        }
    }
}

/** Shutter and session control, thumb-sized because it is used while walking. */
@Composable
private fun PrimaryActions(
    state: CaptureUiState,
    hasCamera: Boolean,
    manager: CaptureManager,
    onExit: () -> Unit,
    onStop: () -> Unit,
) {
    Row(
        horizontalArrangement = Arrangement.spacedBy(10.dp),
        modifier = Modifier.fillMaxWidth(),
    ) {
        if (state.recording) {
            Button(
                enabled = !state.finishing,
                onClick = { manager.takePhoto() },
                modifier = Modifier.weight(2f).height(72.dp),
            ) { Text("PHOTO", style = MaterialTheme.typography.titleLarge, fontWeight = FontWeight.Bold) }
            OutlinedButton(
                enabled = !state.finishing,
                onClick = onStop,
                modifier = Modifier.weight(1f).height(72.dp),
            ) { Text(if (state.finishing) "Saving" else "Stop") }
        } else {
            Button(
                enabled = hasCamera,
                onClick = { manager.start() },
                modifier = Modifier.weight(2f).height(72.dp),
            ) { Text("Start Session", style = MaterialTheme.typography.titleMedium) }
            OutlinedButton(
                onClick = onExit,
                modifier = Modifier.weight(1f).height(72.dp),
            ) { Text("Back") }
        }
    }
}

@Composable
private fun FixLine(fixAge: Double?, solverMode: String, reportedSigmaM: Double?) {
    val fixLost = fixAge == null || fixAge > 3.0
    Text(
        when {
            fixAge == null -> "NO RTK FIX YET"
            fixLost -> String.format(Locale.US, "FIX LOST %.0f s ago", fixAge)
            else -> String.format(
                Locale.US,
                "%s   \u00b1%.2f m reported, expect about \u00b1%.1f m",
                solverMode,
                reportedSigmaM ?: Double.NaN,
                (reportedSigmaM ?: Double.NaN) * CaptureUncertainty.SIGMA_INFLATION,
            )
        },
        style = MaterialTheme.typography.titleSmall,
        fontWeight = FontWeight.Bold,
        color = if (fixLost) BAD else GOOD,
    )
}

@Composable
private fun Counters(state: CaptureUiState, dropped: Int) {
    val blur = state.lastBlurPx
    val blurry = blur != null && blur > CaptureManager.MAX_BLUR_PX
    Text(
        buildString {
            append("${state.photoCount} photos")
            if (state.blurryCount > 0) append("   ${state.blurryCount} blurry")
            if (dropped > 0) append("   $dropped dropped")
        },
        style = MaterialTheme.typography.bodyMedium,
        fontWeight = FontWeight.Bold,
    )
    if (blur != null || state.lastIso > 0) {
        Text(
            buildString {
                blur?.let { append(String.format(Locale.US, "last blur %.1f px", it)) }
                if (state.lastIso > 0) {
                    if (isNotEmpty()) append("   ")
                    append(
                        String.format(
                            Locale.US, "ISO %d at 1/%.0f", state.lastIso,
                            1e9 / state.lastExposureNanos.coerceAtLeast(1L),
                        ),
                    )
                }
            },
            style = MaterialTheme.typography.bodySmall,
            color = if (blurry) BAD else MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/** 4:3 and guaranteed by Camera2 on every device. */
private const val PREVIEW_WIDTH = 640
private const val PREVIEW_HEIGHT = 480
