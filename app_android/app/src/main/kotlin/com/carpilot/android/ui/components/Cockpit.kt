package com.carpilot.android.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.carpilot.android.ui.theme.Accent
import com.carpilot.android.ui.theme.Danger
import com.carpilot.android.ui.theme.DangerDeep
import com.carpilot.android.ui.theme.OnAccent
import com.carpilot.android.ui.theme.Panel
import com.carpilot.android.ui.theme.PanelRaised
import com.carpilot.android.ui.theme.Stroke
import com.carpilot.android.ui.theme.StrokeBright
import com.carpilot.android.ui.theme.TextPrimary
import com.carpilot.android.ui.theme.TextSecondary

val PanelShape = RoundedCornerShape(18.dp)

@Composable
fun CockpitPanel(
    modifier: Modifier = Modifier,
    padding: PaddingValues = PaddingValues(14.dp),
    borderColor: Color = Stroke,
    content: @Composable ColumnScope.() -> Unit,
) {
    Surface(
        modifier = modifier,
        shape = PanelShape,
        color = Panel,
        border = BorderStroke(1.dp, borderColor),
        contentColor = TextPrimary,
    ) {
        Column(modifier = Modifier.padding(padding), content = content)
    }
}

@Composable
fun SectionHeader(
    index: String,
    title: String,
    modifier: Modifier = Modifier,
    hint: String? = null,
    trailing: (@Composable RowScope.() -> Unit)? = null,
) {
    Row(
        modifier = modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(
            text = index,
            color = Accent,
            fontSize = 11.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
            letterSpacing = 1.sp,
        )
        Spacer(Modifier.width(8.dp))
        Text(text = title, style = MaterialTheme.typography.titleMedium, color = TextPrimary)
        if (hint != null) {
            Spacer(Modifier.width(8.dp))
            Text(
                text = hint,
                style = MaterialTheme.typography.labelSmall,
                color = TextSecondary,
                modifier = Modifier.weight(1f),
                maxLines = 1,
            )
        } else {
            Spacer(Modifier.weight(1f))
        }
        if (trailing != null) trailing()
    }
}

@Composable
fun StatusPill(
    text: String,
    color: Color,
    modifier: Modifier = Modifier,
    onClick: (() -> Unit)? = null,
) {
    val shape = RoundedCornerShape(50)
    val base = modifier
        .clip(shape)
        .background(color.copy(alpha = 0.10f), shape)
        .border(1.dp, color.copy(alpha = 0.32f), shape)
    Row(
        modifier = (if (onClick != null) base.clickable(onClick = onClick) else base)
            .padding(horizontal = 9.dp, vertical = 4.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.Center,
    ) {
        Box(Modifier.size(6.dp).clip(CircleShape).background(color))
        Spacer(Modifier.width(6.dp))
        Text(
            text = text,
            color = color,
            style = MaterialTheme.typography.labelSmall,
            fontWeight = FontWeight.SemiBold,
            maxLines = 1,
        )
    }
}

enum class ActionTone { PRIMARY, SECONDARY, DANGER, QUIET }

@Composable
fun CockpitButton(
    text: String,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    tone: ActionTone = ActionTone.PRIMARY,
    leading: (@Composable () -> Unit)? = null,
) {
    val container = when (tone) {
        ActionTone.PRIMARY -> Accent
        ActionTone.SECONDARY -> PanelRaised
        ActionTone.DANGER -> DangerDeep
        ActionTone.QUIET -> Color.Transparent
    }
    val content = when (tone) {
        ActionTone.PRIMARY -> OnAccent
        ActionTone.SECONDARY -> TextPrimary
        ActionTone.DANGER -> Danger
        ActionTone.QUIET -> TextSecondary
    }
    val outline = when (tone) {
        ActionTone.PRIMARY -> Accent
        ActionTone.SECONDARY -> StrokeBright
        ActionTone.DANGER -> Danger.copy(alpha = 0.55f)
        ActionTone.QUIET -> Color.Transparent
    }
    Button(
        onClick = onClick,
        enabled = enabled,
        modifier = modifier.heightIn(min = 46.dp),
        shape = RoundedCornerShape(13.dp),
        border = BorderStroke(1.dp, if (enabled) outline else Stroke),
        contentPadding = PaddingValues(horizontal = 14.dp, vertical = 8.dp),
        colors = ButtonDefaults.buttonColors(
            containerColor = container,
            contentColor = content,
            disabledContainerColor = if (tone == ActionTone.QUIET) Color.Transparent else PanelRaised.copy(alpha = 0.55f),
            disabledContentColor = TextSecondary.copy(alpha = 0.55f),
        ),
        elevation = null,
    ) {
        if (leading != null) {
            leading()
            Spacer(Modifier.width(7.dp))
        }
        Text(text = text, style = MaterialTheme.typography.labelLarge, maxLines = 1)
    }
}
