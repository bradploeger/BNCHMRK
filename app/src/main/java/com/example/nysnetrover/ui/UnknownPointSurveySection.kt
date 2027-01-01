package com.example.nysnetrover.ui

import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.FilterChip
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import com.example.nysnetrover.data.UnknownPointRunSettings
import com.example.nysnetrover.gnss.KnownMarkReference
import com.example.nysnetrover.gnss.NyspLongIslandProjection
import com.example.nysnetrover.gnss.ReferenceInputFormat
import com.example.nysnetrover.gnss.UnknownPointAccuracySummary
import com.example.nysnetrover.gnss.UnknownPointAnalyzer
import com.example.nysnetrover.gnss.UnknownPointPrecisionSummary
import com.example.nysnetrover.gnss.UnknownPointSample
import com.example.nysnetrover.gnss.UnknownPointTest
import java.time.Instant
import java.time.ZoneId
import java.time.format.DateTimeFormatter
import java.util.Locale

/** Execution state of an active multi-sample unknown-point occupation run. */
enum class MultiSamplePhase {
    IDLE,
    SETTLING_RESET,
    WAITING_FOR_RTK_LOCK,
    RECORDING_SAMPLE,
    WAITING_FOR_NEXT,
}

/** Live UI snapshot of an in-progress 5-sample (or N-sample) unknown-point occupation. */
data class ActiveMultiSampleState(
    val phase: MultiSamplePhase = MultiSamplePhase.IDLE,
    val pointName: String = "",
    val currentSampleIndex: Int = 1,
    val targetSampleCount: Int = 5,
    val sampleElapsedSec: Int = 0,
    val sampleDurationSec: Int = 30,
    val currentSampleEpochCount: Int = 0,
    val completedSamples: List<UnknownPointSample> = emptyList(),
    val statusNote: String = "",
) {
    val isActive: Boolean get() = phase != MultiSamplePhase.IDLE
}

/**
 * Main-screen card for running a multi-sample (default 5-sample) static survey over an unknown
 * Queens County survey mark, reviewing immediate precision (repeatability), and launching saved
 * test history / post-hoc accuracy verification / CSV & JSON sharing.
 */
@Composable
fun UnknownPointSurveyCard(
    pointName: String,
    pointNotes: String,
    settings: UnknownPointRunSettings,
    activeState: ActiveMultiSampleState,
    hasPermission: Boolean,
    otherSessionRunning: Boolean,
    savedTestCount: Int,
    latestCompletedTest: UnknownPointTest?,
    lastShareMessage: String?,
    onPointNameChange: (String) -> Unit,
    onPointNotesChange: (String) -> Unit,
    onSettingsChange: (UnknownPointRunSettings) -> Unit,
    onStartRun: () -> Unit,
    onStartNextSample: () -> Unit,
    onForceStartRecording: () -> Unit,
    onCaptureSampleNow: () -> Unit,
    onStopAndSaveRun: () -> Unit,
    onCancelRun: () -> Unit,
    onOpenHistory: () -> Unit,
    onOpenTestDetail: (UnknownPointTest) -> Unit,
    onShareTestCsv: (UnknownPointTest) -> Unit,
    onRetestPoint: (UnknownPointTest) -> Unit,
) {
    var northText by remember { mutableStateOf(formatOffsetCompact(settings.antennaOffsetNorthM)) }
    var eastText by remember { mutableStateOf(formatOffsetCompact(settings.antennaOffsetEastM)) }
    var upText by remember { mutableStateOf(formatOffsetCompact(settings.antennaOffsetUpM)) }

    androidx.compose.runtime.LaunchedEffect(settings.antennaOffsetNorthM) {
        if ((northText.toDoubleOrNull() ?: 0.0) != settings.antennaOffsetNorthM) {
            northText = formatOffsetCompact(settings.antennaOffsetNorthM)
        }
    }
    androidx.compose.runtime.LaunchedEffect(settings.antennaOffsetEastM) {
        if ((eastText.toDoubleOrNull() ?: 0.0) != settings.antennaOffsetEastM) {
            eastText = formatOffsetCompact(settings.antennaOffsetEastM)
        }
    }
    androidx.compose.runtime.LaunchedEffect(settings.antennaOffsetUpM) {
        if ((upText.toDoubleOrNull() ?: 0.0) != settings.antennaOffsetUpM) {
            upText = formatOffsetCompact(settings.antennaOffsetUpM)
        }
    }

    Card(
        modifier = Modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.secondaryContainer),
    ) {
        Column(
            modifier = Modifier.padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Column(modifier = Modifier.weight(1f)) {
                    Text(
                        "Unknown Point — Multi-Sample Survey",
                        style = MaterialTheme.typography.titleMedium,
                        fontWeight = FontWeight.SemiBold,
                    )
                    Text(
                        "Run 5 independent samples to check precision now & verify accuracy once official mark data arrives",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSecondaryContainer,
                    )
                }
            }

            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedButton(onClick = onOpenHistory) {
                    Text("Saved Tests ($savedTestCount)")
                }
                if (latestCompletedTest != null && !activeState.isActive) {
                    OutlinedButton(onClick = { onOpenTestDetail(latestCompletedTest) }) {
                        Text("Inspect Last")
                    }
                }
            }

            if (!activeState.isActive) {
                OutlinedTextField(
                    value = pointName,
                    onValueChange = onPointNameChange,
                    label = { Text("Point ID (optional — auto-generates fresh name each run)") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedTextField(
                    value = pointNotes,
                    onValueChange = onPointNotesChange,
                    label = { Text("Location / Stamping Notes (optional)") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )

                Text("Samples & Duration per Sample", style = MaterialTheme.typography.labelMedium)
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    listOf(3, 5, 7, 10).forEach { count ->
                        FilterChip(
                            selected = settings.targetSampleCount == count,
                            onClick = { onSettingsChange(settings.copy(targetSampleCount = count)) },
                            label = { Text("$count samples") },
                        )
                    }
                }
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    listOf(10, 15, 20, 30, 60, 90, 120).forEach { sec ->
                        FilterChip(
                            selected = settings.sampleDurationSec == sec,
                            onClick = { onSettingsChange(settings.copy(sampleDurationSec = sec)) },
                            label = { Text("${sec}s each") },
                        )
                    }
                }

                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    FilterChip(
                        selected = settings.resetFilterBetweenSamples,
                        onClick = {
                            onSettingsChange(
                                settings.copy(resetFilterBetweenSamples = !settings.resetFilterBetweenSamples),
                            )
                        },
                        label = { Text("Reset EKF each sample") },
                    )
                    FilterChip(
                        selected = settings.autoAdvance,
                        onClick = {
                            onSettingsChange(settings.copy(autoAdvance = !settings.autoAdvance))
                        },
                        label = {
                            Text(if (settings.autoAdvance) "Auto-advance (hands-free)" else "Pause between samples")
                        },
                    )
                }

                Text(
                    "Antenna Offset from Mark (m) — removed so saved coords are on the mark",
                    style = MaterialTheme.typography.labelMedium,
                )
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    OutlinedTextField(
                        value = northText,
                        onValueChange = {
                            northText = it
                            onSettingsChange(
                                settings.copy(antennaOffsetNorthM = it.toDoubleOrNull() ?: 0.0),
                            )
                        },
                        label = { Text("N (m)") },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                        modifier = Modifier.weight(1f),
                    )
                    OutlinedTextField(
                        value = eastText,
                        onValueChange = {
                            eastText = it
                            onSettingsChange(
                                settings.copy(antennaOffsetEastM = it.toDoubleOrNull() ?: 0.0),
                            )
                        },
                        label = { Text("E (m)") },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                        modifier = Modifier.weight(1f),
                    )
                    OutlinedTextField(
                        value = upText,
                        onValueChange = {
                            upText = it
                            onSettingsChange(
                                settings.copy(antennaOffsetUpM = it.toDoubleOrNull() ?: 0.0),
                            )
                        },
                        label = { Text("Up (m)") },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                        modifier = Modifier.weight(1f),
                    )
                }

                val totalMinutes = (settings.targetSampleCount * settings.sampleDurationSec) / 60.0
                Button(
                    enabled = hasPermission && !otherSessionRunning,
                    onClick = onStartRun,
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text(
                        String.format(
                            Locale.US,
                            "Start %d-Sample Run (%ds each, ~%.1f min)",
                            settings.targetSampleCount,
                            settings.sampleDurationSec,
                            totalMinutes,
                        ),
                    )
                }
            } else {
                // Active multi-sample run panel
                Surface(
                    color = MaterialTheme.colorScheme.surface,
                    shape = MaterialTheme.shapes.small,
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Column(
                        modifier = Modifier.padding(12.dp),
                        verticalArrangement = Arrangement.spacedBy(6.dp),
                    ) {
                        val phaseTitle = when (activeState.phase) {
                            MultiSamplePhase.SETTLING_RESET ->
                                "Resetting EKF before Sample ${activeState.currentSampleIndex} / ${activeState.targetSampleCount}..."
                            MultiSamplePhase.WAITING_FOR_RTK_LOCK ->
                                "Sample ${activeState.currentSampleIndex} / ${activeState.targetSampleCount} — Waiting for RTK lock..."
                            MultiSamplePhase.RECORDING_SAMPLE ->
                                "Sample ${activeState.currentSampleIndex} / ${activeState.targetSampleCount} — " +
                                    "${activeState.sampleElapsedSec}s / ${activeState.sampleDurationSec}s"
                            MultiSamplePhase.WAITING_FOR_NEXT ->
                                "Sample ${activeState.completedSamples.size} / ${activeState.targetSampleCount} saved — Ready for Sample ${activeState.currentSampleIndex}"
                            MultiSamplePhase.IDLE -> ""
                        }
                        Text(
                            "${activeState.pointName}: $phaseTitle",
                            style = MaterialTheme.typography.titleSmall,
                            fontWeight = FontWeight.Bold,
                            color = MaterialTheme.colorScheme.primary,
                        )

                        val overallProgress = when (activeState.phase) {
                            MultiSamplePhase.RECORDING_SAMPLE -> {
                                val doneFrac = activeState.completedSamples.size.toFloat()
                                val curFrac = (activeState.sampleElapsedSec.toFloat() /
                                    activeState.sampleDurationSec.coerceAtLeast(1))
                                    .coerceIn(0f, 1f)
                                ((doneFrac + curFrac) / activeState.targetSampleCount.coerceAtLeast(1))
                                    .coerceIn(0f, 1f)
                            }
                            else -> (activeState.completedSamples.size.toFloat() /
                                activeState.targetSampleCount.coerceAtLeast(1)).coerceIn(0f, 1f)
                        }
                        LinearProgressIndicator(
                            progress = { overallProgress },
                            modifier = Modifier.fillMaxWidth(),
                        )

                        if (activeState.statusNote.isNotBlank()) {
                            Text(activeState.statusNote, style = MaterialTheme.typography.bodySmall)
                        }
                        if (activeState.phase == MultiSamplePhase.RECORDING_SAMPLE) {
                            Text(
                                "Epochs captured in this sample: ${activeState.currentSampleEpochCount}",
                                style = MaterialTheme.typography.bodySmall,
                            )
                        }

                        // Running live precision preview once >= 2 samples are in
                        val livePrec = remember(activeState.completedSamples.size) {
                            UnknownPointAnalyzer.computePrecisionFromSamples(activeState.completedSamples)
                        }
                        if (livePrec != null) {
                            val drmsStr = livePrec.drms2dM?.let { formatMetersOrCm(it) } ?: "need ≥2 samples"
                            Text(
                                "Completed ${activeState.completedSamples.size}/${activeState.targetSampleCount} • " +
                                    "Live 2D DRMS: $drmsStr • Max spread: ${formatMetersOrCm(livePrec.maxPairwiseSpread2dM)}",
                                style = MaterialTheme.typography.bodySmall,
                                fontWeight = FontWeight.Medium,
                            )
                        }

                        Row(
                            modifier = Modifier.fillMaxWidth(),
                            horizontalArrangement = Arrangement.spacedBy(8.dp),
                        ) {
                            when (activeState.phase) {
                                MultiSamplePhase.WAITING_FOR_NEXT -> {
                                    Button(onClick = onStartNextSample) {
                                        Text("Start Sample ${activeState.currentSampleIndex}")
                                    }
                                }
                                MultiSamplePhase.WAITING_FOR_RTK_LOCK -> {
                                    OutlinedButton(onClick = onForceStartRecording) {
                                        Text("Start Now")
                                    }
                                }
                                MultiSamplePhase.RECORDING_SAMPLE -> {
                                    OutlinedButton(
                                        enabled = activeState.currentSampleEpochCount > 0,
                                        onClick = onCaptureSampleNow,
                                    ) {
                                        Text("Capture Now")
                                    }
                                }
                                else -> Unit
                            }
                            if (activeState.completedSamples.isNotEmpty()) {
                                OutlinedButton(onClick = onStopAndSaveRun) {
                                    Text("Finish & Save")
                                }
                            }
                            TextButton(onClick = onCancelRun) {
                                Text("Cancel")
                            }
                        }
                    }
                }
            }

            // Latest completed test quick-summary panel
            if (latestCompletedTest != null && !activeState.isActive) {
                val precision = remember(latestCompletedTest) {
                    UnknownPointAnalyzer.computePrecision(latestCompletedTest)
                }
                val accuracy = remember(latestCompletedTest) {
                    UnknownPointAnalyzer.computeAccuracy(latestCompletedTest)
                }
                if (precision != null) {
                    HorizontalDivider()
                    Surface(
                        color = MaterialTheme.colorScheme.surface,
                        shape = MaterialTheme.shapes.small,
                        modifier = Modifier.fillMaxWidth(),
                    ) {
                        Column(
                            modifier = Modifier.padding(10.dp),
                            verticalArrangement = Arrangement.spacedBy(4.dp),
                        ) {
                            Text(
                                "Latest: ${latestCompletedTest.pointName} (${precision.sampleCount}/${latestCompletedTest.targetSampleCount} samples)",
                                style = MaterialTheme.typography.titleSmall,
                                fontWeight = FontWeight.Bold,
                            )
                            Text(
                                String.format(
                                    Locale.US,
                                    "Mean NAD83(2011): %.8f, %.8f | h=%s",
                                    precision.meanLatNad83Deg,
                                    precision.meanLonNad83Deg,
                                    precision.meanEllipHeightNad83M?.let {
                                        String.format(Locale.US, "%.3f m", it)
                                    } ?: "N/A",
                                ),
                                style = MaterialTheme.typography.bodySmall,
                            )
                            Text(
                                String.format(
                                    Locale.US,
                                    "NYSP LI (EPSG:2263): E %.2f ft, N %.2f ft",
                                    precision.nyspEastingUsFt,
                                    precision.nyspNorthingUsFt,
                                ),
                                style = MaterialTheme.typography.bodySmall,
                            )
                            val precLine = buildString {
                                append("Precision — ")
                                precision.drms2dM?.let { append("2D DRMS: ${formatMetersOrCm(it)}") }
                                    ?: append("1 sample")
                                precision.twoDrms95M?.let { append(" | 2DRMS(95%): ${formatMetersOrCm(it)}") }
                                append(" | Max Spread: ${formatMetersOrCm(precision.maxPairwiseSpread2dM)}")
                            }
                            Text(
                                precLine,
                                style = MaterialTheme.typography.bodySmall,
                                fontWeight = FontWeight.Medium,
                                color = MaterialTheme.colorScheme.primary,
                            )
                            precision.bftConsensus?.let { bft ->
                                val bftText = if (bft.hasDiscardedOutliers) {
                                    "BFT Quorum (${bft.quorumCount}/${bft.totalSampleCount}, excl #${bft.discardedSampleIndices.joinToString("/#")}): " +
                                        "2D DRMS ${bft.drms2dM?.let { formatMetersOrCm(it) } ?: "N/A"} " +
                                        "(shift ${formatMetersOrCm(bft.shiftFromRawMean2dM)})"
                                } else {
                                    "✓ BFT Quorum (${bft.quorumCount}/${bft.totalSampleCount}): 0 outliers discarded"
                                }
                                Text(
                                    bftText,
                                    style = MaterialTheme.typography.bodySmall,
                                    fontWeight = FontWeight.SemiBold,
                                    color = MaterialTheme.colorScheme.secondary,
                                )
                            }
                            if (accuracy != null) {
                                Text(
                                    "Verified Accuracy vs ${accuracy.reference.officialMarkId.ifBlank { "Official Mark" }}: " +
                                        "Mean 2D Err ${formatMetersOrCm(accuracy.meanMetrics.horizontalErrorM)} " +
                                        "(dN ${formatSignedMeters(accuracy.meanMetrics.deltaNorthM)}, " +
                                        "dE ${formatSignedMeters(accuracy.meanMetrics.deltaEastM)})",
                                    style = MaterialTheme.typography.bodySmall,
                                    fontWeight = FontWeight.SemiBold,
                                    color = MaterialTheme.colorScheme.tertiary,
                                )
                            } else {
                                Text(
                                    "Accuracy: Pending official mark coordinates from Topographical Office",
                                    style = MaterialTheme.typography.labelSmall,
                                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                                )
                            }
                            Row(
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .horizontalScroll(rememberScrollState()),
                                horizontalArrangement = Arrangement.spacedBy(8.dp),
                            ) {
                                Button(onClick = { onOpenTestDetail(latestCompletedTest) }) {
                                    Text(
                                        if (latestCompletedTest.knownReference == null) {
                                            "Verify Accuracy / Details"
                                        } else {
                                            "View Details"
                                        },
                                    )
                                }
                                OutlinedButton(onClick = { onShareTestCsv(latestCompletedTest) }) {
                                    Text("Export CSV")
                                }
                                OutlinedButton(onClick = { onRetestPoint(latestCompletedTest) }) {
                                    Text("Re-test Point")
                                }
                            }
                        }
                    }
                }
            }

            lastShareMessage?.let { msg ->
                Text(
                    msg,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSecondaryContainer,
                )
            }
        }
    }
}

/**
 * Full-height manager dialog listing all saved multi-sample unknown-point tests across
 * different Queens County survey marks, with bulk CSV/JSON export and per-test inspection.
 */
@Composable
fun UnknownPointHistoryDialog(
    tests: List<UnknownPointTest>,
    onDismiss: () -> Unit,
    onSelectTest: (UnknownPointTest) -> Unit,
    onExportAllCsv: () -> Unit,
    onExportAllJson: () -> Unit,
) {
    Dialog(
        onDismissRequest = onDismiss,
        properties = DialogProperties(usePlatformDefaultWidth = false),
    ) {
        Surface(
            modifier = Modifier
                .fillMaxWidth(0.95f)
                .fillMaxHeight(0.88f),
            shape = MaterialTheme.shapes.large,
            tonalElevation = 6.dp,
        ) {
            Column(
                modifier = Modifier.padding(16.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(modifier = Modifier.weight(1f)) {
                        Text("Saved Unknown Point Tests", style = MaterialTheme.typography.titleMedium)
                        Text(
                            "${tests.size} saved test(s) — tap any test for precision breakdown & accuracy entry",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    TextButton(onClick = onDismiss) { Text("Close") }
                }

                if (tests.isNotEmpty()) {
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(onClick = onExportAllCsv) { Text("Export All CSV") }
                        OutlinedButton(onClick = onExportAllJson) { Text("Export All JSON") }
                    }
                }

                HorizontalDivider()

                if (tests.isEmpty()) {
                    Text(
                        "No unknown-point tests recorded yet. Enter a point name and tap 'Start 5-Sample Run' to collect your first Queens County survey mark.",
                        style = MaterialTheme.typography.bodyMedium,
                        modifier = Modifier.padding(vertical = 16.dp),
                    )
                } else {
                    LazyColumn(
                        modifier = Modifier.weight(1f),
                        verticalArrangement = Arrangement.spacedBy(8.dp),
                    ) {
                        items(tests, key = { it.id }) { test ->
                            val precision = remember(test) { UnknownPointAnalyzer.computePrecision(test) }
                            val accuracy = remember(test) { UnknownPointAnalyzer.computeAccuracy(test) }
                            Card(
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .clickable { onSelectTest(test) },
                                colors = CardDefaults.cardColors(
                                    containerColor = MaterialTheme.colorScheme.surfaceVariant,
                                ),
                            ) {
                                Column(
                                    modifier = Modifier.padding(12.dp),
                                    verticalArrangement = Arrangement.spacedBy(3.dp),
                                ) {
                                    Row(
                                        modifier = Modifier.fillMaxWidth(),
                                        horizontalArrangement = Arrangement.SpaceBetween,
                                        verticalAlignment = Alignment.CenterVertically,
                                    ) {
                                        Text(
                                            test.pointName,
                                            style = MaterialTheme.typography.titleSmall,
                                            fontWeight = FontWeight.Bold,
                                            modifier = Modifier.weight(1f),
                                        )
                                        Text(
                                            formatShortTimestamp(test.completedAtMs),
                                            style = MaterialTheme.typography.labelSmall,
                                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                                        )
                                    }
                                    if (test.notes.isNotBlank()) {
                                        Text(
                                            test.notes,
                                            style = MaterialTheme.typography.bodySmall,
                                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                                        )
                                    }
                                    if (precision != null) {
                                        val drmsText = precision.drms2dM?.let { formatMetersOrCm(it) } ?: "N/A"
                                        val bftBadge = precision.bftConsensus?.let { bft ->
                                            if (bft.hasDiscardedOutliers) {
                                                " • BFT ${bft.quorumCount}/${bft.totalSampleCount}: ${bft.drms2dM?.let { formatMetersOrCm(it) } ?: "N/A"}"
                                            } else {
                                                ""
                                            }
                                        }.orEmpty()
                                        Text(
                                            "${precision.sampleCount}/${test.targetSampleCount} samples × ${test.sampleDurationSec}s " +
                                                "(${precision.floatRtkCount} RTK) • DRMS: $drmsText$bftBadge",
                                            style = MaterialTheme.typography.bodySmall,
                                        )
                                        Text(
                                            String.format(
                                                Locale.US,
                                                "NAD83: %.7f, %.7f | NYSP: E %.1f, N %.1f ft",
                                                precision.meanLatNad83Deg,
                                                precision.meanLonNad83Deg,
                                                precision.nyspEastingUsFt,
                                                precision.nyspNorthingUsFt,
                                            ),
                                            style = MaterialTheme.typography.labelSmall,
                                        )
                                    }
                                    if (accuracy != null) {
                                        Text(
                                            "✓ Verified vs ${accuracy.reference.officialMarkId.ifBlank { "Mark" }}: " +
                                                "Mean 2D Err ${formatMetersOrCm(accuracy.meanMetrics.horizontalErrorM)} | " +
                                                "2D RMSE ${formatMetersOrCm(accuracy.trueHorizontalRmseM)}",
                                            style = MaterialTheme.typography.labelMedium,
                                            fontWeight = FontWeight.SemiBold,
                                            color = MaterialTheme.colorScheme.primary,
                                        )
                                    } else {
                                        Text(
                                            "Tap to inspect precision or enter official mark coordinates",
                                            style = MaterialTheme.typography.labelSmall,
                                            color = MaterialTheme.colorScheme.secondary,
                                        )
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

/**
 * Detailed inspection dialog for a single saved [UnknownPointTest], displaying:
 * - Mean NAD 83(2011) (DD & DMS) and NYSP Long Island (EPSG:2263 ftUS & EPSG:32118 m) coordinates
 * - Complete repeatability/precision statistics (σN, σE, σU, 2D DRMS, 2DRMS 95%, max spread)
 * - Post-hoc accuracy verification panel (with "Enter / Edit Official Mark Coordinates")
 * - Sample-by-sample residual table
 * - CSV / JSON export, Re-test Point, and Delete controls
 */
@Composable
fun UnknownPointDetailDialog(
    test: UnknownPointTest,
    onDismiss: () -> Unit,
    onSaveKnownReference: (KnownMarkReference?) -> Unit,
    onShareCsv: () -> Unit,
    onShareJson: () -> Unit,
    onRetestPoint: () -> Unit,
    onDeleteTest: () -> Unit,
) {
    val precision = remember(test) { UnknownPointAnalyzer.computePrecision(test) }
    val accuracy = remember(test) { UnknownPointAnalyzer.computeAccuracy(test) }
    var showVerifyEditor by remember { mutableStateOf(false) }

    Dialog(
        onDismissRequest = onDismiss,
        properties = DialogProperties(usePlatformDefaultWidth = false),
    ) {
        Surface(
            modifier = Modifier
                .fillMaxWidth(0.95f)
                .fillMaxHeight(0.92f),
            shape = MaterialTheme.shapes.large,
            tonalElevation = 6.dp,
        ) {
            Column(
                modifier = Modifier
                    .padding(16.dp)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(10.dp),
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(modifier = Modifier.weight(1f)) {
                        Text(
                            test.pointName,
                            style = MaterialTheme.typography.titleLarge,
                            fontWeight = FontWeight.Bold,
                        )
                        Text(
                            "${formatShortTimestamp(test.completedAtMs)} • " +
                                "${test.samples.size}/${test.targetSampleCount} samples × ${test.sampleDurationSec}s • " +
                                "${test.dynamicsMode} • EKF Reset=${if (test.resetFilterBetweenSamples) "ON" else "OFF"}",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    TextButton(onClick = onDismiss) { Text("Close") }
                }

                if (test.notes.isNotBlank()) {
                    Text("Notes: ${test.notes}", style = MaterialTheme.typography.bodySmall)
                }
                Text(
                    String.format(
                        Locale.US,
                        "Antenna Offset Removed: N %+.3f m, E %+.3f m, Up %+.3f m",
                        test.antennaOffsetNorthM,
                        test.antennaOffsetEastM,
                        test.antennaOffsetUpM,
                    ),
                    style = MaterialTheme.typography.bodySmall,
                )

                if (precision != null) {
                    PrecisionSummarySection(precision = precision)
                }

                AccuracyVerificationSection(
                    test = test,
                    accuracy = accuracy,
                    onEditReference = { showVerifyEditor = true },
                    onClearReference = { onSaveKnownReference(null) },
                )

                if (precision != null) {
                    SampleTableSection(
                        test = test,
                        precision = precision,
                        accuracy = accuracy,
                    )
                }

                HorizontalDivider()
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    Button(onClick = onShareCsv) { Text("Export / Share CSV") }
                    OutlinedButton(onClick = onShareJson) { Text("Export / Share JSON") }
                    OutlinedButton(onClick = onRetestPoint) { Text("Re-test Point") }
                    TextButton(onClick = onDeleteTest) {
                        Text("Delete", color = MaterialTheme.colorScheme.error)
                    }
                }
            }
        }
    }

    if (showVerifyEditor) {
        VerifyMarkReferenceDialog(
            pointName = test.pointName,
            existing = test.knownReference,
            onDismiss = { showVerifyEditor = false },
            onSave = { ref ->
                onSaveKnownReference(ref)
                showVerifyEditor = false
            },
        )
    }
}

@Composable
private fun PrecisionSummarySection(precision: UnknownPointPrecisionSummary) {
    Card(
        modifier = Modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceVariant),
    ) {
        Column(
            modifier = Modifier.padding(12.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Text(
                "Observed Monument Position & Precision",
                style = MaterialTheme.typography.titleSmall,
                fontWeight = FontWeight.Bold,
            )
            Text(
                String.format(
                    Locale.US,
                    "NAD 83(2011) DD: %.8f, %.8f",
                    precision.meanLatNad83Deg,
                    precision.meanLonNad83Deg,
                ),
                style = MaterialTheme.typography.bodySmall,
                fontWeight = FontWeight.Medium,
            )
            Text(
                "NAD 83(2011) DMS: ${NyspLongIslandProjection.formatDms(precision.meanLatNad83Deg, true)}, " +
                    NyspLongIslandProjection.formatDms(precision.meanLonNad83Deg, false),
                style = MaterialTheme.typography.bodySmall,
            )
            Text(
                "Ellipsoidal Ht (NAD83): " + (
                    precision.meanEllipHeightNad83M?.let {
                        String.format(
                            Locale.US,
                            "%.3f m (%.2f ftUS)",
                            it,
                            it * NyspLongIslandProjection.METERS_TO_US_SURVEY_FEET,
                        )
                    } ?: "N/A"
                    ),
                style = MaterialTheme.typography.bodySmall,
            )
            Text(
                String.format(
                    Locale.US,
                    "NYSP Long Island (EPSG:2263 ftUS): E %.3f, N %.3f",
                    precision.nyspEastingUsFt,
                    precision.nyspNorthingUsFt,
                ),
                style = MaterialTheme.typography.bodySmall,
            )
            Text(
                String.format(
                    Locale.US,
                    "NYSP Long Island (EPSG:32118 m): E %.3f, N %.3f",
                    precision.nyspEastingM,
                    precision.nyspNorthingM,
                ),
                style = MaterialTheme.typography.bodySmall,
            )

            HorizontalDivider(modifier = Modifier.padding(vertical = 4.dp))

            val drmsStr = precision.drms2dM?.let { formatMetersOrCm(it) } ?: "N/A"
            val twoDrmsStr = precision.twoDrms95M?.let { formatMetersOrCm(it) } ?: "N/A"
            Text(
                "2D DRMS (1σ): $drmsStr  |  2DRMS (~95%): $twoDrmsStr",
                style = MaterialTheme.typography.bodyMedium,
                fontWeight = FontWeight.Bold,
                color = MaterialTheme.colorScheme.primary,
            )
            Text(
                "σN: ${precision.stdDevNorthM?.let { formatMetersOrCm(it) } ?: "N/A"}  |  " +
                    "σE: ${precision.stdDevEastM?.let { formatMetersOrCm(it) } ?: "N/A"}  |  " +
                    "σU: ${precision.stdDevUpM?.let { formatMetersOrCm(it) } ?: "N/A"}",
                style = MaterialTheme.typography.bodySmall,
            )
            Text(
                "Max from Mean: ${formatMetersOrCm(precision.maxOffsetFromMean2dM)}  |  " +
                    "Max Pairwise Spread: ${formatMetersOrCm(precision.maxPairwiseSpread2dM)}",
                style = MaterialTheme.typography.bodySmall,
            )
            Text(
                "Modes: ${precision.floatRtkCount} FLOAT_RTK, ${precision.dgnssCount} DGNSS_CODE, ${precision.uncorrectedCount} UNCORRECTED",
                style = MaterialTheme.typography.bodySmall,
            )

            precision.bftConsensus?.let { bft ->
                HorizontalDivider(modifier = Modifier.padding(vertical = 4.dp))
                Text(
                    if (bft.hasDiscardedOutliers) {
                        "BFT Spatial Consensus (${bft.quorumCount}/${bft.totalSampleCount} Quorum — Discarded #${bft.discardedSampleIndices.joinToString(", #")})"
                    } else {
                        "BFT Spatial Consensus (${bft.quorumCount}/${bft.totalSampleCount} Quorum — No Outliers Discarded)"
                    },
                    style = MaterialTheme.typography.titleSmall,
                    fontWeight = FontWeight.Bold,
                    color = MaterialTheme.colorScheme.secondary,
                )
                if (bft.hasDiscardedOutliers) {
                    Text(
                        String.format(
                            Locale.US,
                            "Consensus NAD83: %.8f, %.8f | h=%s",
                            bft.consensusLatNad83Deg,
                            bft.consensusLonNad83Deg,
                            bft.consensusEllipHeightNad83M?.let { String.format(Locale.US, "%.3f m", it) } ?: "N/A",
                        ),
                        style = MaterialTheme.typography.bodySmall,
                        fontWeight = FontWeight.Medium,
                    )
                    Text(
                        String.format(
                            Locale.US,
                            "Consensus NYSP LI (ftUS): E %.3f, N %.3f",
                            bft.nyspEastingUsFt,
                            bft.nyspNorthingUsFt,
                        ),
                        style = MaterialTheme.typography.bodySmall,
                    )
                    Text(
                        "Consensus 2D DRMS: ${bft.drms2dM?.let { formatMetersOrCm(it) } ?: "N/A"}  |  " +
                            "Max Spread: ${formatMetersOrCm(bft.maxPairwiseSpread2dM)}  |  " +
                            "Mean Shift: ${formatMetersOrCm(bft.shiftFromRawMean2dM)}",
                        style = MaterialTheme.typography.bodySmall,
                        fontWeight = FontWeight.SemiBold,
                        color = MaterialTheme.colorScheme.primary,
                    )
                }
                Text(
                    "Gate: 2D Geometric Median + Rayleigh MAD (threshold ${formatMetersOrCm(bft.rejectionThresholdM)}, max ${bft.maxFaultsTolerated} fault(s))",
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }

            precision.warnings.forEach { w ->
                Text("Note: $w", style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
            }
        }
    }
}

@Composable
private fun AccuracyVerificationSection(
    test: UnknownPointTest,
    accuracy: UnknownPointAccuracySummary?,
    onEditReference: () -> Unit,
    onClearReference: () -> Unit,
) {
    Card(
        modifier = Modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.tertiaryContainer),
    ) {
        Column(
            modifier = Modifier.padding(12.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Text(
                "Accuracy Verification (Official Mark Data)",
                style = MaterialTheme.typography.titleSmall,
                fontWeight = FontWeight.Bold,
            )
            if (accuracy == null) {
                Text(
                    "No official coordinates entered yet. Once the Queens County Topographical Office sends the mark data, enter it here (Lat/Lon DD, DMS, or NYSP Long Island US ft) to compute true accuracy.",
                    style = MaterialTheme.typography.bodySmall,
                )
                Button(onClick = onEditReference) {
                    Text("Enter Official Mark Coordinates")
                }
            } else {
                val ref = accuracy.reference
                val m = accuracy.meanMetrics
                if (ref.officialMarkId.isNotBlank() || ref.sourceNote.isNotBlank()) {
                    Text(
                        listOf(ref.officialMarkId, ref.sourceNote).filter { it.isNotBlank() }.joinToString(" • "),
                        style = MaterialTheme.typography.bodySmall,
                        fontWeight = FontWeight.SemiBold,
                    )
                }
                Text(
                    String.format(
                        Locale.US,
                        "Official (%s): %.8f, %.8f | h=%s",
                        ref.referenceFrame,
                        ref.latitudeDeg,
                        ref.longitudeDeg,
                        ref.ellipsoidalHeightM?.let { String.format(Locale.US, "%.3f m", it) } ?: "N/A",
                    ),
                    style = MaterialTheme.typography.bodySmall,
                )
                if (ref.originalInputSummary.isNotBlank()) {
                    Text(
                        "Entered as: ${ref.originalInputSummary}",
                        style = MaterialTheme.typography.labelSmall,
                    )
                }

                HorizontalDivider()

                Text(
                    "Mean 2D Accuracy Error: ${formatMetersOrCm(m.horizontalErrorM)}",
                    style = MaterialTheme.typography.titleMedium,
                    fontWeight = FontWeight.Bold,
                    color = MaterialTheme.colorScheme.primary,
                )
                accuracy.consensusMetrics?.let { cm ->
                    if (test.samples.size >= 4 &&
                        kotlin.math.abs(cm.horizontalErrorM - m.horizontalErrorM) > 1e-4
                    ) {
                        Text(
                            "BFT Consensus 2D Error: ${formatMetersOrCm(cm.horizontalErrorM)} " +
                                "(dN ${formatSignedMeters(cm.deltaNorthM)}, dE ${formatSignedMeters(cm.deltaEastM)})",
                            style = MaterialTheme.typography.bodyMedium,
                            fontWeight = FontWeight.SemiBold,
                            color = MaterialTheme.colorScheme.secondary,
                        )
                    }
                }
                val upText = m.deltaUpM?.let { formatSignedMeters(it) } ?: "N/A"
                Text(
                    "Mean Bias: dN ${formatSignedMeters(m.deltaNorthM)}  |  dE ${formatSignedMeters(m.deltaEastM)}  |  dU $upText",
                    style = MaterialTheme.typography.bodySmall,
                )
                val err3dText = m.error3dM?.let { formatMetersOrCm(it) } ?: "N/A"
                Text(
                    String.format(
                        Locale.US,
                        "Mean 3D Error: %s  |  Bearing: %.0f° (%s)",
                        err3dText,
                        m.bearingDeg,
                        cardinalDirection(m.bearingDeg),
                    ),
                    style = MaterialTheme.typography.bodySmall,
                )
                Text(
                    "Across ${test.samples.size} Samples — True 2D RMSE: ${formatMetersOrCm(accuracy.trueHorizontalRmseM)} " +
                        "(min ${formatMetersOrCm(accuracy.minHorizontalErrorM)}, max ${formatMetersOrCm(accuracy.maxHorizontalErrorM)})",
                    style = MaterialTheme.typography.bodySmall,
                    fontWeight = FontWeight.Medium,
                )
                accuracy.trueVerticalRmseM?.let { vRmse ->
                    Text(
                        "True Vertical RMSE: ${formatMetersOrCm(vRmse)}",
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
                if (m.datumConversionNote.isNotBlank()) {
                    Text(
                        "Datum: ${m.datumConversionNote}",
                        style = MaterialTheme.typography.labelSmall,
                    )
                }
                m.warnings.forEach { w ->
                    Text("Note: $w", style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
                }
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    OutlinedButton(onClick = onEditReference) { Text("Edit Mark Data") }
                    TextButton(onClick = onClearReference) { Text("Clear") }
                }
            }
        }
    }
}

@Composable
private fun SampleTableSection(
    test: UnknownPointTest,
    precision: UnknownPointPrecisionSummary,
    accuracy: UnknownPointAccuracySummary?,
) {
    val precMap = precision.sampleResiduals.associateBy { it.sampleIndex }
    val accMap = accuracy?.sampleErrors?.associateBy { it.sampleIndex }.orEmpty()

    Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Text(
            "Individual Samples (${test.samples.size})",
            style = MaterialTheme.typography.titleSmall,
            fontWeight = FontWeight.Bold,
        )
        test.samples.forEach { s ->
            val pRes = precMap[s.sampleIndex]
            val aRes = accMap[s.sampleIndex]?.metrics
            Surface(
                color = MaterialTheme.colorScheme.surfaceVariant,
                shape = MaterialTheme.shapes.small,
                modifier = Modifier.fillMaxWidth(),
            ) {
                Column(
                    modifier = Modifier.padding(10.dp),
                    verticalArrangement = Arrangement.spacedBy(2.dp),
                ) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                    ) {
                        val bftFlag = if (pRes?.isBftOutlier == true) " [BFT DISCARDED]" else ""
                        Text(
                            "Sample #${s.sampleIndex} • ${s.solverMode} (${s.epochCount} ep, ${s.durationSec}s)$bftFlag",
                            style = MaterialTheme.typography.labelLarge,
                            fontWeight = FontWeight.SemiBold,
                            color = if (pRes?.isBftOutlier == true) {
                                MaterialTheme.colorScheme.error
                            } else {
                                MaterialTheme.colorScheme.onSurface
                            },
                        )
                        s.estimatedHzSigmaM?.let { sig ->
                            Text(
                                "σ=${formatMetersOrCm(sig)}",
                                style = MaterialTheme.typography.labelSmall,
                            )
                        }
                    }
                    Text(
                        String.format(
                            Locale.US,
                            "NAD83: %.8f, %.8f | h=%s | Sats=%d DDΦ=%d",
                            s.monumentLatNad83Deg,
                            s.monumentLonNad83Deg,
                            s.monumentEllipHeightNad83M?.let { String.format(Locale.US, "%.3fm", it) } ?: "N/A",
                            s.matchedSats,
                            s.ddPhasePairs,
                        ),
                        style = MaterialTheme.typography.bodySmall,
                    )
                    if (pRes != null) {
                        val duStr = pRes.deltaUpM?.let { formatSignedMeters(it) } ?: "N/A"
                        Text(
                            "vs Mean: 2D ${formatMetersOrCm(pRes.horizontalOffsetM)} " +
                                "(dN ${formatSignedMeters(pRes.deltaNorthM)}, dE ${formatSignedMeters(pRes.deltaEastM)}, dU $duStr)",
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                    if (aRes != null) {
                        val duStr = aRes.deltaUpM?.let { formatSignedMeters(it) } ?: "N/A"
                        Text(
                            "vs Official Mark: 2D ${formatMetersOrCm(aRes.horizontalErrorM)} " +
                                "(dN ${formatSignedMeters(aRes.deltaNorthM)}, dE ${formatSignedMeters(aRes.deltaEastM)}, dU $duStr)",
                            style = MaterialTheme.typography.bodySmall,
                            fontWeight = FontWeight.Medium,
                            color = MaterialTheme.colorScheme.primary,
                        )
                    }
                }
            }
        }
    }
}

/**
 * Dialog for entering official published mark coordinates received from the Queens County
 * Topographical Office (supports Decimal Degrees, DMS, NYSP Long Island US Survey Feet EPSG:2263,
 * and NYSP Long Island Meters EPSG:32118, with live parsed preview).
 */
@Composable
fun VerifyMarkReferenceDialog(
    pointName: String,
    existing: KnownMarkReference?,
    onDismiss: () -> Unit,
    onSave: (KnownMarkReference) -> Unit,
) {
    var officialId by remember { mutableStateOf(existing?.officialMarkId ?: pointName) }
    var sourceNote by remember {
        mutableStateOf(existing?.sourceNote?.ifBlank { "Queens County Topographical Bureau" } ?: "Queens County Topographical Bureau")
    }
    var inputFormat by remember {
        mutableStateOf(existing?.inputFormat ?: ReferenceInputFormat.LAT_LON_DD_OR_DMS)
    }
    var datum by remember { mutableStateOf(existing?.referenceFrame ?: "NAD 83(2011)") }

    // Input fields
    var latOrNorthingInput by remember {
        mutableStateOf(
            when {
                existing == null -> ""
                existing.inputFormat == ReferenceInputFormat.LAT_LON_DD_OR_DMS ->
                    String.format(Locale.US, "%.8f", existing.latitudeDeg)
                existing.inputFormat == ReferenceInputFormat.NYSP_LI_US_FEET ->
                    String.format(
                        Locale.US,
                        "%.3f",
                        NyspLongIslandProjection.geodeticToUsFeet(existing.latitudeDeg, existing.longitudeDeg).northing,
                    )
                else ->
                    String.format(
                        Locale.US,
                        "%.3f",
                        NyspLongIslandProjection.geodeticToMeters(existing.latitudeDeg, existing.longitudeDeg).northing,
                    )
            },
        )
    }
    var lonOrEastingInput by remember {
        mutableStateOf(
            when {
                existing == null -> ""
                existing.inputFormat == ReferenceInputFormat.LAT_LON_DD_OR_DMS ->
                    String.format(Locale.US, "%.8f", existing.longitudeDeg)
                existing.inputFormat == ReferenceInputFormat.NYSP_LI_US_FEET ->
                    String.format(
                        Locale.US,
                        "%.3f",
                        NyspLongIslandProjection.geodeticToUsFeet(existing.latitudeDeg, existing.longitudeDeg).easting,
                    )
                else ->
                    String.format(
                        Locale.US,
                        "%.3f",
                        NyspLongIslandProjection.geodeticToMeters(existing.latitudeDeg, existing.longitudeDeg).easting,
                    )
            },
        )
    }
    var heightInput by remember {
        mutableStateOf(existing?.ellipsoidalHeightM?.let { String.format(Locale.US, "%.3f", it) } ?: "")
    }
    var heightInUsFeet by remember { mutableStateOf(false) }

    val parsedLatLon: Pair<Double, Double>? = remember(inputFormat, latOrNorthingInput, lonOrEastingInput) {
        when (inputFormat) {
            ReferenceInputFormat.LAT_LON_DD_OR_DMS -> {
                val lat = NyspLongIslandProjection.parseAngleDegrees(latOrNorthingInput, isLongitude = false)
                val lon = NyspLongIslandProjection.parseAngleDegrees(lonOrEastingInput, isLongitude = true)
                if (lat != null && lon != null) lat to lon else null
            }
            ReferenceInputFormat.NYSP_LI_US_FEET -> {
                val easting = lonOrEastingInput.trim().replace(",", "").toDoubleOrNull()
                val northing = latOrNorthingInput.trim().replace(",", "").toDoubleOrNull()
                if (easting != null && northing != null) {
                    NyspLongIslandProjection.usFeetToGeodetic(easting, northing)
                } else {
                    null
                }
            }
            ReferenceInputFormat.NYSP_LI_METERS -> {
                val easting = lonOrEastingInput.trim().replace(",", "").toDoubleOrNull()
                val northing = latOrNorthingInput.trim().replace(",", "").toDoubleOrNull()
                if (easting != null && northing != null) {
                    NyspLongIslandProjection.metersToGeodetic(easting, northing)
                } else {
                    null
                }
            }
        }
    }

    val parsedHeightM: Double? = remember(heightInput, heightInUsFeet) {
        val raw = heightInput.trim().replace(",", "").toDoubleOrNull() ?: return@remember null
        if (heightInUsFeet) raw * NyspLongIslandProjection.US_SURVEY_FOOT_TO_METERS else raw
    }

    Dialog(
        onDismissRequest = onDismiss,
        properties = DialogProperties(usePlatformDefaultWidth = false),
    ) {
        Surface(
            modifier = Modifier
                .fillMaxWidth(0.95f)
                .fillMaxHeight(0.88f),
            shape = MaterialTheme.shapes.large,
            tonalElevation = 6.dp,
        ) {
            Column(
                modifier = Modifier
                    .padding(16.dp)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text("Enter Official Mark Data", style = MaterialTheme.typography.titleMedium)
                    TextButton(onClick = onDismiss) { Text("Cancel") }
                }

                OutlinedTextField(
                    value = officialId,
                    onValueChange = { officialId = it },
                    label = { Text("Official Mark / Monument ID") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )
                OutlinedTextField(
                    value = sourceNote,
                    onValueChange = { sourceNote = it },
                    label = { Text("Source (e.g. Queens Topo Bureau Datasheet)") },
                    singleLine = true,
                    modifier = Modifier.fillMaxWidth(),
                )

                Text("Coordinate Format", style = MaterialTheme.typography.labelMedium)
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    ReferenceInputFormat.entries.forEach { fmt ->
                        FilterChip(
                            selected = inputFormat == fmt,
                            onClick = { inputFormat = fmt },
                            label = { Text(fmt.label) },
                        )
                    }
                }

                Text("Horizontal Datum", style = MaterialTheme.typography.labelMedium)
                val datumOptions = listOf("NAD 83(2011)", "NAD 83(1996)", "NAD 83(1986)", "WGS 84")
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    datumOptions.forEach { d ->
                        FilterChip(
                            selected = datum == d,
                            onClick = { datum = d },
                            label = { Text(d) },
                        )
                    }
                }

                when (inputFormat) {
                    ReferenceInputFormat.LAT_LON_DD_OR_DMS -> {
                        OutlinedTextField(
                            value = latOrNorthingInput,
                            onValueChange = { latOrNorthingInput = it },
                            label = { Text("Latitude (e.g. 40.74215678 or 40 44 31.764 N)") },
                            singleLine = true,
                            modifier = Modifier.fillMaxWidth(),
                        )
                        OutlinedTextField(
                            value = lonOrEastingInput,
                            onValueChange = { lonOrEastingInput = it },
                            label = { Text("Longitude (e.g. -73.88421234 or 73 53 03.164 W)") },
                            singleLine = true,
                            modifier = Modifier.fillMaxWidth(),
                        )
                    }
                    ReferenceInputFormat.NYSP_LI_US_FEET -> {
                        OutlinedTextField(
                            value = lonOrEastingInput,
                            onValueChange = { lonOrEastingInput = it },
                            label = { Text("Easting X (US Survey Feet, e.g. 1016250.45)") },
                            singleLine = true,
                            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                            modifier = Modifier.fillMaxWidth(),
                        )
                        OutlinedTextField(
                            value = latOrNorthingInput,
                            onValueChange = { latOrNorthingInput = it },
                            label = { Text("Northing Y (US Survey Feet, e.g. 209680.12)") },
                            singleLine = true,
                            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                            modifier = Modifier.fillMaxWidth(),
                        )
                    }
                    ReferenceInputFormat.NYSP_LI_METERS -> {
                        OutlinedTextField(
                            value = lonOrEastingInput,
                            onValueChange = { lonOrEastingInput = it },
                            label = { Text("Easting X (Meters, e.g. 309753.75)") },
                            singleLine = true,
                            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                            modifier = Modifier.fillMaxWidth(),
                        )
                        OutlinedTextField(
                            value = latOrNorthingInput,
                            onValueChange = { latOrNorthingInput = it },
                            label = { Text("Northing Y (Meters, e.g. 63910.62)") },
                            singleLine = true,
                            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                            modifier = Modifier.fillMaxWidth(),
                        )
                    }
                }

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    OutlinedTextField(
                        value = heightInput,
                        onValueChange = { heightInput = it },
                        label = {
                            Text(
                                if (heightInUsFeet) {
                                    "Ellipsoidal Ht (ftUS, optional)"
                                } else {
                                    "Ellipsoidal Ht (m, optional)"
                                },
                            )
                        },
                        singleLine = true,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                        modifier = Modifier.weight(1f),
                    )
                    FilterChip(
                        selected = !heightInUsFeet,
                        onClick = { heightInUsFeet = false },
                        label = { Text("m") },
                    )
                    FilterChip(
                        selected = heightInUsFeet,
                        onClick = { heightInUsFeet = true },
                        label = { Text("ftUS") },
                    )
                }

                Surface(
                    color = MaterialTheme.colorScheme.surfaceVariant,
                    shape = MaterialTheme.shapes.small,
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Column(modifier = Modifier.padding(10.dp)) {
                        if (parsedLatLon != null) {
                            val (lat, lon) = parsedLatLon
                            val nyspFt = NyspLongIslandProjection.geodeticToUsFeet(lat, lon)
                            Text(
                                String.format(
                                    Locale.US,
                                    "Parsed: %.8f, %.8f (%s)",
                                    lat,
                                    lon,
                                    datum,
                                ),
                                style = MaterialTheme.typography.bodySmall,
                                fontWeight = FontWeight.SemiBold,
                            )
                            Text(
                                String.format(
                                    Locale.US,
                                    "NYSP LI (ftUS): E %.2f, N %.2f | Ellip Ht: %s",
                                    nyspFt.easting,
                                    nyspFt.northing,
                                    parsedHeightM?.let { String.format(Locale.US, "%.3f m", it) } ?: "None",
                                ),
                                style = MaterialTheme.typography.labelSmall,
                            )
                        } else {
                            Text(
                                "Enter valid coordinates above to preview & verify.",
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                    }
                }

                Spacer(modifier = Modifier.height(4.dp))
                Button(
                    enabled = parsedLatLon != null,
                    onClick = {
                        val (lat, lon) = parsedLatLon ?: return@Button
                        val summary = when (inputFormat) {
                            ReferenceInputFormat.LAT_LON_DD_OR_DMS ->
                                "$latOrNorthingInput, $lonOrEastingInput"
                            ReferenceInputFormat.NYSP_LI_US_FEET ->
                                "NYSP LI ftUS E=${lonOrEastingInput.trim()}, N=${latOrNorthingInput.trim()}"
                            ReferenceInputFormat.NYSP_LI_METERS ->
                                "NYSP LI m E=${lonOrEastingInput.trim()}, N=${latOrNorthingInput.trim()}"
                        }
                        onSave(
                            KnownMarkReference(
                                officialMarkId = officialId.trim(),
                                sourceNote = sourceNote.trim(),
                                referenceFrame = datum,
                                latitudeDeg = lat,
                                longitudeDeg = lon,
                                ellipsoidalHeightM = parsedHeightM,
                                inputFormat = inputFormat,
                                originalInputSummary = summary,
                                enteredAtMs = System.currentTimeMillis(),
                            ),
                        )
                    },
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text("Save & Compute Accuracy")
                }
            }
        }
    }
}

private fun formatOffsetCompact(value: Double): String =
    if (value == 0.0) "0" else String.format(Locale.US, "%.3f", value).trimEnd('0').trimEnd('.')

private fun formatMetersOrCm(meters: Double): String = when {
    meters >= 1000.0 -> String.format(Locale.US, "%.3f km", meters / 1000.0)
    meters < 1.0 -> String.format(Locale.US, "%.3f m (%.1f cm)", meters, meters * 100.0)
    else -> String.format(Locale.US, "%.3f m", meters)
}

private fun formatSignedMeters(meters: Double): String =
    String.format(Locale.US, "%+.3f m", meters)

private fun formatShortTimestamp(epochMs: Long): String {
    if (epochMs <= 0L) return ""
    val fmt = DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm", Locale.US)
    return fmt.format(Instant.ofEpochMilli(epochMs).atZone(ZoneId.systemDefault()))
}

private fun cardinalDirection(bearingDeg: Double): String {
    val dirs = arrayOf("N", "NE", "E", "SE", "S", "SW", "W", "NW")
    val idx = (((bearingDeg + 22.5) % 360.0) / 45.0).toInt().coerceIn(0, 7)
    return dirs[idx]
}
