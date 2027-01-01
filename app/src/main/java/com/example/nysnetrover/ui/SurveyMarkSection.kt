package com.example.nysnetrover.ui

import android.content.Intent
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
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.FilterChip
import androidx.compose.material3.HorizontalDivider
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
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import androidx.core.net.toUri
import com.example.nysnetrover.data.NgsDatasheetClient
import com.example.nysnetrover.gnss.MarkErrorMetrics
import com.example.nysnetrover.gnss.SessionErrorSummary
import com.example.nysnetrover.gnss.SurveyMark
import java.util.Locale

/**
 * Main-screen card displaying the currently selected NOAA NGS [SurveyMark], editable physical
 * antenna offset controls (`N`, `E`, `Up` in meters), live ENU / 2D / 3D error metrics, datum
 * conversion confirmation (`EPSG:10334` vs matched NAD 83), and 60 s session RMS statistics.
 */
@Composable
fun SurveyMarkCard(
    selectedMark: SurveyMark?,
    errorMetrics: MarkErrorMetrics?,
    sessionErrorSummary: SessionErrorSummary?,
    onOpenPicker: () -> Unit,
    onClearMark: () -> Unit,
    onUpdateAntennaOffset: (northM: Double, eastM: Double, upM: Double) -> Unit,
) {
    val context = LocalContext.current

    Card(
        modifier = Modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceVariant),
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
                    Text("NGS Geodetic Survey Mark", style = MaterialTheme.typography.titleMedium)
                    Text(
                        "≤ 27 km of the Empire State Building • Recovered (excl. NOT FOUND)",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }

            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(onClick = onOpenPicker) {
                    Text(if (selectedMark == null) "Select Nearby Mark" else "Change Mark")
                }
                if (selectedMark != null) {
                    OutlinedButton(onClick = onClearMark) {
                        Text("Clear")
                    }
                }
            }

            if (selectedMark == null) {
                Text(
                    "Choose a nearby NOAA NGS benchmark to compare your live position against published coordinates.",
                    style = MaterialTheme.typography.bodySmall,
                )
            } else {
                HorizontalDivider()

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(
                        "${selectedMark.name} (${selectedMark.pid})",
                        style = MaterialTheme.typography.titleSmall,
                        fontWeight = FontWeight.Bold,
                        modifier = Modifier.weight(1f),
                    )
                    // Opens full official NOAA datasheet (including "to reach" recovery instructions)
                    selectedMark.datasheetUrl?.let { url ->
                        TextButton(
                            onClick = {
                                context.startActivity(Intent(Intent.ACTION_VIEW, url.toUri()))
                            },
                        ) {
                            Text("Datasheet")
                        }
                    }
                }

                val datumLine = buildString {
                    append(selectedMark.referenceFrame)
                    if (selectedMark.epoch.isNotBlank()) append(" (${selectedMark.epoch})")
                    if (selectedMark.posSource.isNotBlank()) append(" • ${selectedMark.posSource}")
                    if (selectedMark.satUse) append(" • GNSS")
                }
                Text(datumLine, style = MaterialTheme.typography.bodySmall)

                val statusLine = buildString {
                    if (selectedMark.condition.isNotBlank()) append("Cond: ${selectedMark.condition}")
                    if (selectedMark.lastRecovered.isNotBlank()) {
                        if (isNotEmpty()) append(" • ")
                        append("Rec: ${formatRecoveryDate(selectedMark.lastRecovered)}")
                    }
                    if (selectedMark.stability.isNotBlank()) {
                        if (isNotEmpty()) append(" • ")
                        append("Stab: ${selectedMark.stability}")
                    }
                }
                if (statusLine.isNotEmpty()) {
                    Text(statusLine, style = MaterialTheme.typography.bodySmall)
                }

                val latStr = selectedMark.latitudeDeg?.let { String.format(Locale.US, "%.8f", it) } ?: "-"
                val lonStr = selectedMark.longitudeDeg?.let { String.format(Locale.US, "%.8f", it) } ?: "-"
                val ellipStr = selectedMark.ellipsoidalHeightM?.let {
                    val suffix = if (selectedMark.ellipsoidalHeightDerived) " m (est.)" else " m"
                    String.format(Locale.US, "%.3f%s", it, suffix)
                } ?: "N/A"
                Text(
                    "Ref: $latStr, $lonStr | Ellip Ht: $ellipStr",
                    style = MaterialTheme.typography.bodySmall,
                )

                val details = listOfNotNull(
                    selectedMark.stamping.takeIf { it.isNotBlank() }?.let { "Stamping: $it" },
                    selectedMark.monumentType.takeIf { it.isNotBlank() }?.let { "Type: $it" },
                    selectedMark.networkAccuracyHzCm?.let {
                        String.format(Locale.US, "NGS Net Acc Hz: %.2f cm", it)
                    },
                )
                if (details.isNotEmpty()) {
                    Text(details.joinToString(" | "), style = MaterialTheme.typography.bodySmall)
                }

                AntennaOffsetEditor(
                    mark = selectedMark,
                    onUpdateAntennaOffset = onUpdateAntennaOffset,
                )

                HorizontalDivider()

                if (errorMetrics == null) {
                    Text(
                        "Waiting for live GPS fix to compute error vs ${selectedMark.pid}...",
                        style = MaterialTheme.typography.bodySmall,
                    )
                } else {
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
                                "Live 2D Error: ${formatErrorDistance(errorMetrics.horizontalErrorM)}",
                                style = MaterialTheme.typography.titleMedium,
                                fontWeight = FontWeight.Bold,
                                color = MaterialTheme.colorScheme.primary,
                            )
                            val upText = errorMetrics.deltaUpM?.let {
                                String.format(Locale.US, "%+.3f m", it)
                            } ?: "N/A"
                            Text(
                                String.format(
                                    Locale.US,
                                    "dN: %+.3f m  |  dE: %+.3f m  |  dU: %s",
                                    errorMetrics.deltaNorthM,
                                    errorMetrics.deltaEastM,
                                    upText,
                                ),
                                style = MaterialTheme.typography.bodySmall,
                            )
                            val err3dText = errorMetrics.error3dM?.let { formatErrorDistance(it) } ?: "N/A"
                            Text(
                                String.format(
                                    Locale.US,
                                    "3D Error: %s  |  Bearing: %.0f° (%s)",
                                    err3dText,
                                    errorMetrics.bearingDeg,
                                    cardinalDirection(errorMetrics.bearingDeg),
                                ),
                                style = MaterialTheme.typography.bodySmall,
                            )
                            if (errorMetrics.datumConversionNote.isNotBlank()) {
                                Text(
                                    "Datum: ${errorMetrics.datumConversionNote}",
                                    style = MaterialTheme.typography.labelSmall,
                                    color = MaterialTheme.colorScheme.secondary,
                                )
                            }

                            if (sessionErrorSummary != null) {
                                HorizontalDivider(modifier = Modifier.padding(vertical = 4.dp))
                                Text(
                                    "Session (${sessionErrorSummary.sampleCount} epochs): " +
                                        "2D RMS ${formatErrorDistance(sessionErrorSummary.horizontalRmsM)} " +
                                        "(min ${formatErrorDistance(sessionErrorSummary.minHorizontalErrorM)}, " +
                                        "max ${formatErrorDistance(sessionErrorSummary.maxHorizontalErrorM)})",
                                    style = MaterialTheme.typography.bodySmall,
                                    fontWeight = FontWeight.Medium,
                                )
                                val meanUpStr = sessionErrorSummary.meanUpM?.let {
                                    String.format(Locale.US, "%+.3f m", it)
                                } ?: "N/A"
                                Text(
                                    String.format(
                                        Locale.US,
                                        "Mean Offset: dN %+.3f m, dE %+.3f m, dU %s",
                                        sessionErrorSummary.meanNorthM,
                                        sessionErrorSummary.meanEastM,
                                        meanUpStr,
                                    ),
                                    style = MaterialTheme.typography.bodySmall,
                                )
                            }

                            errorMetrics.warnings.forEach { warning ->
                                Text(
                                    "Note: $warning",
                                    style = MaterialTheme.typography.bodySmall,
                                    color = MaterialTheme.colorScheme.error,
                                )
                            }
                        }
                    }
                }
            }
        }
    }
}

/**
 * Compact 3-field editor for compensating the vector FROM the survey disk TO the phone's GNSS
 * antenna phase center (typically `Up = 1.0..1.5 m` when handheld or on a monopod).
 */
@Composable
private fun AntennaOffsetEditor(
    mark: SurveyMark,
    onUpdateAntennaOffset: (northM: Double, eastM: Double, upM: Double) -> Unit,
) {
    var northText by remember(mark.pid) { mutableStateOf(formatOffsetInput(mark.antennaOffsetNorthM)) }
    var eastText by remember(mark.pid) { mutableStateOf(formatOffsetInput(mark.antennaOffsetEastM)) }
    var upText by remember(mark.pid) { mutableStateOf(formatOffsetInput(mark.antennaOffsetUpM)) }

    Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Text(
            "Antenna Offset from Mark (m) — e.g. Up = pole/hand height",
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
                    onUpdateAntennaOffset(
                        it.toDoubleOrNull() ?: 0.0,
                        eastText.toDoubleOrNull() ?: 0.0,
                        upText.toDoubleOrNull() ?: 0.0,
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
                    onUpdateAntennaOffset(
                        northText.toDoubleOrNull() ?: 0.0,
                        it.toDoubleOrNull() ?: 0.0,
                        upText.toDoubleOrNull() ?: 0.0,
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
                    onUpdateAntennaOffset(
                        northText.toDoubleOrNull() ?: 0.0,
                        eastText.toDoubleOrNull() ?: 0.0,
                        it.toDoubleOrNull() ?: 0.0,
                    )
                },
                label = { Text("Up (m)") },
                singleLine = true,
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                modifier = Modifier.weight(1f),
            )
        }
    }
}

/**
 * Full-height searchable picker dialog for the bundled New York City recovered NGS mark catalog
 * (2,038 marks), supporting live filtering by text, `Good Only`, `Adjusted`, and `GNSS 3D` chips,
 * direct online PID lookup, and on-demand live NOAA refresh.
 */
@Composable
fun SurveyMarkPickerDialog(
    marks: List<SurveyMark>,
    isLoading: Boolean,
    sourceLabel: String,
    sortedFromUserGps: Boolean,
    errorMessage: String?,
    onDismiss: () -> Unit,
    onRefreshFromNoaa: () -> Unit,
    onLookupPid: (String) -> Unit,
    onSelectMark: (SurveyMark) -> Unit,
) {
    var query by remember { mutableStateOf("") }
    var goodOnly by remember { mutableStateOf(false) }
    var adjustedOnly by remember { mutableStateOf(false) }
    var gnssControlOnly by remember { mutableStateOf(false) }

    val filteredMarks = remember(marks, query, goodOnly, adjustedOnly, gnssControlOnly) {
        val q = query.trim().lowercase(Locale.US)
        marks.filter { mark ->
            if (goodOnly && !mark.condition.equals("GOOD", ignoreCase = true)) return@filter false
            if (adjustedOnly && !mark.posSource.equals("ADJUSTED", ignoreCase = true)) return@filter false
            if (gnssControlOnly && !mark.isHighPrecisionGnssControl) return@filter false
            if (q.isNotEmpty()) {
                val matches = mark.pid.lowercase(Locale.US).contains(q) ||
                    mark.name.lowercase(Locale.US).contains(q) ||
                    mark.stamping.lowercase(Locale.US).contains(q) ||
                    mark.stateCounty.lowercase(Locale.US).contains(q)
                if (!matches) return@filter false
            }
            true
        }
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
                modifier = Modifier.padding(16.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(modifier = Modifier.weight(1f)) {
                        Text("Select NGS Survey Mark", style = MaterialTheme.typography.titleMedium)
                        Text(
                            if (sortedFromUserGps) {
                                "Sorted by distance from your GPS • $sourceLabel"
                            } else {
                                "Sorted from ${NgsDatasheetClient.DEFAULT_ANCHOR_LABEL} • $sourceLabel"
                            },
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    TextButton(onClick = onDismiss) { Text("Close") }
                }

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    OutlinedTextField(
                        value = query,
                        onValueChange = { query = it },
                        label = { Text("Filter name / PID / county") },
                        singleLine = true,
                        modifier = Modifier.weight(1f),
                    )
                    OutlinedButton(
                        enabled = query.trim().length >= 5 && !isLoading,
                        onClick = { onLookupPid(query.trim()) },
                    ) {
                        Text("PID")
                    }
                }

                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    FilterChip(
                        selected = goodOnly,
                        onClick = { goodOnly = !goodOnly },
                        label = { Text("Good Only") },
                    )
                    FilterChip(
                        selected = adjustedOnly,
                        onClick = { adjustedOnly = !adjustedOnly },
                        label = { Text("Adjusted") },
                    )
                    FilterChip(
                        selected = gnssControlOnly,
                        onClick = { gnssControlOnly = !gnssControlOnly },
                        label = { Text("GNSS 3D") },
                    )
                }

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(
                        "Showing ${filteredMarks.size} of ${marks.size} marks",
                        style = MaterialTheme.typography.bodySmall,
                    )
                    TextButton(
                        enabled = !isLoading,
                        onClick = onRefreshFromNoaa,
                    ) {
                        if (isLoading) {
                            CircularProgressIndicator(modifier = Modifier.size(16.dp), strokeWidth = 2.dp)
                            Spacer(modifier = Modifier.width(6.dp))
                        }
                        Text("Refresh NOAA")
                    }
                }

                errorMessage?.let {
                    Text(it, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
                }

                HorizontalDivider()

                if (filteredMarks.isEmpty() && !isLoading) {
                    Text(
                        "No marks match your current filters. Try disabling 'GNSS 3D' or 'Adjusted', or search a PID directly.",
                        style = MaterialTheme.typography.bodyMedium,
                        modifier = Modifier.padding(vertical = 16.dp),
                    )
                } else {
                    LazyColumn(
                        modifier = Modifier.weight(1f),
                        verticalArrangement = Arrangement.spacedBy(8.dp),
                    ) {
                        items(filteredMarks, key = { it.pid }) { mark ->
                            SurveyMarkListItem(
                                mark = mark,
                                onClick = { onSelectMark(mark) },
                            )
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun SurveyMarkListItem(
    mark: SurveyMark,
    onClick: () -> Unit,
) {
    Card(
        modifier = Modifier
            .fillMaxWidth()
            .clickable(onClick = onClick),
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceVariant),
    ) {
        Column(
            modifier = Modifier.padding(12.dp),
            verticalArrangement = Arrangement.spacedBy(2.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    mark.name,
                    style = MaterialTheme.typography.titleSmall,
                    fontWeight = FontWeight.SemiBold,
                    modifier = Modifier.weight(1f),
                )
                mark.distanceFromSearchM?.let { dist ->
                    Text(
                        formatDistance(dist),
                        style = MaterialTheme.typography.labelMedium,
                        color = MaterialTheme.colorScheme.primary,
                    )
                }
            }

            val meta = buildString {
                append("PID: ${mark.pid}")
                if (mark.lastRecovered.isNotBlank()) append(" • Rec: ${formatRecoveryDate(mark.lastRecovered)}")
                if (mark.condition.isNotBlank()) append(" • ${mark.condition}")
                if (mark.stability.isNotBlank()) append(" • Stab ${mark.stability}")
            }
            Text(meta, style = MaterialTheme.typography.bodySmall)

            val geo = buildString {
                append(mark.referenceFrame)
                if (mark.posSource.isNotBlank()) append(" • ${mark.posSource}")
                if (mark.satUse) append(" • GNSS")
                mark.ellipsoidalHeightM?.let { h ->
                    val tag = if (mark.ellipsoidalHeightDerived) "~" else ""
                    append(String.format(Locale.US, " • h=%s%.2fm", tag, h))
                }
            }
            Text(
                geo,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )

            val extra = listOfNotNull(
                mark.stateCounty.takeIf { it.isNotBlank() },
                mark.stamping.takeIf { it.isNotBlank() }?.let { "Stamp: $it" },
            ).joinToString(" • ")
            if (extra.isNotEmpty()) {
                Spacer(modifier = Modifier.height(2.dp))
                Text(
                    extra,
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

private fun formatOffsetInput(value: Double): String =
    if (value == 0.0) "0" else String.format(Locale.US, "%.3f", value).trimEnd('0').trimEnd('.')

private fun formatRecoveryDate(raw: String): String {
    val s = raw.trim()
    return if (s.length == 8 && s.all { it.isDigit() }) {
        "${s.substring(0, 4)}-${s.substring(4, 6)}-${s.substring(6, 8)}"
    } else {
        s
    }
}

private fun formatDistance(meters: Double): String =
    if (meters >= 1000.0) {
        String.format(Locale.US, "%.2f km", meters / 1000.0)
    } else {
        String.format(Locale.US, "%.0f m", meters)
    }

private fun formatErrorDistance(meters: Double): String = when {
    meters >= 1000.0 -> String.format(Locale.US, "%.3f km (%.1f m)", meters / 1000.0, meters)
    meters < 1.0 -> String.format(Locale.US, "%.3f m (%.1f cm)", meters, meters * 100.0)
    else -> String.format(Locale.US, "%.3f m", meters)
}

private fun cardinalDirection(bearingDeg: Double): String {
    val dirs = arrayOf("N", "NE", "E", "SE", "S", "SW", "W", "NW")
    val idx = (((bearingDeg + 22.5) % 360.0) / 45.0).toInt().coerceIn(0, 7)
    return dirs[idx]
}
